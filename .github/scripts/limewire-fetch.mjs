// Downloads a file from a LimeWire share link using a headless browser.
// The share link carries the decryption key in the URL fragment, so the
// page's own JS performs metadata lookup/decryption; we just capture the
// resulting browser download.
import { chromium } from "playwright";
import fs from "node:fs";

const LINK = process.env.LW_LINK;
const OUT = process.env.LW_OUT || "download.bin";
const NAV_TIMEOUT = 60_000;

if (!LINK) {
  console.error("LW_LINK is not set");
  process.exit(2);
}

const browser = await chromium.launch({ headless: true, args: ["--no-sandbox"] });
const context = await browser.newContext({ acceptDownloads: true });
const page = await context.newPage();

const netLog = [];
const log = (s) => {
  console.log(s);
  netLog.push(s);
};
page.on("request", (r) => log(`REQ ${r.method()} ${r.url()}`));
page.on("response", (r) => {
  const ct = r.headers()["content-type"] || "";
  const cd = r.headers()["content-disposition"] || "";
  log(`RES ${r.status()} ${r.url()} ct=${ct}${cd ? ` cd=${cd}` : ""}`);
});
page.on("console", (m) => {
  if (m.type() === "error") log(`CONSOLE-ERR ${m.text()}`);
});
page.on("popup", (p) => log(`POPUP ${p.url()}`));
page.on("framenavigated", (f) => {
  if (f === page.mainFrame()) log(`NAV ${f.url()}`);
});

// Catch downloads from the main page AND any popup/worker-initiated ones.
let gotDownload = null;
let resolveDownload = null;
const downloadPromise = new Promise((r) => (resolveDownload = r));
context.on("download", (d) => {
  gotDownload = d;
  log(`DOWNLOAD-EVENT suggested=${d.suggestedFilename()} url=${d.url()}`);
  resolveDownload(d);
});

const race = (ms) =>
  Promise.race([downloadPromise, new Promise((r) => setTimeout(() => r(null), ms))]);

const consentButtons = [
  "Accept all",
  "Accept All",
  "Accept",
  "Reject all",
  "Reject All",
  "Got it",
  "Continue",
  "I agree",
  "OK",
];
async function dismissConsent() {
  for (const t of consentButtons) {
    try {
      await page.click(`button:has-text("${t}")`, { timeout: 700 });
      log(`dismissed consent: ${t}`);
      await page.waitForTimeout(500);
    } catch {
      /* not present */
    }
  }
}

async function enumerateControls() {
  try {
    const controls = await page.$$eval("button, a, [role=button]", (els) =>
      els
        .slice(0, 80)
        .map((e) => ({
          tag: e.tagName,
          text: (e.innerText || "").trim().replace(/\s+/g, " ").slice(0, 80),
          href: e.getAttribute("href"),
          cls: (e.className || "").toString().slice(0, 80),
        }))
        .filter((c) => c.text || c.href)
    );
    log(`--- controls on page ---\n${JSON.stringify(controls, null, 1)}\n--- end controls ---`);
  } catch (e) {
    log(`enumerate failed: ${e.message}`);
  }
}

async function tryClickDownload() {
  const selectors = [
    'button:has-text("Download")',
    'a:has-text("Download")',
    '[role="button"]:has-text("Download")',
    'button:has-text("Save")',
    'a[download]',
    'button:has-text("Start")',
  ];
  for (const sel of selectors) {
    try {
      await page.click(sel, { timeout: 3000 });
      log(`clicked: ${sel}`);
      return true;
    } catch {
      log(`no match: ${sel}`);
    }
  }
  return false;
}

function writeDiagnostics(errMsg) {
  try {
    fs.writeFileSync("netlog.txt", netLog.join("\n"));
  } catch {}
  (async () => {
    try {
      const text = await page.innerText("body");
      fs.writeFileSync("pagetext.txt", text.slice(0, 8000));
      const short = text.replace(/\s+/g, " ").slice(0, 250);
      console.log(`::error title=LimeWire download failed::${errMsg} | page: ${short}`);
    } catch {}
    try {
      fs.writeFileSync("page-snapshot.html", await page.content());
    } catch {}
    try {
      await page.screenshot({ path: "page-screenshot.png", fullPage: true });
    } catch {}
  })();
}

let download = null;
let errorMsg = "unknown";
try {
  log(`navigating to share link...`);
  await page.goto(LINK, { waitUntil: "domcontentloaded", timeout: NAV_TIMEOUT });

  // 1) maybe the download starts automatically
  download = await race(15_000);

  // 2) dismiss consent overlays, click the download button(s)
  if (!download) {
    await page.waitForTimeout(3000);
    await dismissConsent();
    await enumerateControls();
    if (await tryClickDownload()) {
      download = await race(25_000);
    }
  }

  // 3) retry: wait longer for any "preparing..." phase, click again
  if (!download) {
    log("waiting for any preparing phase...");
    download = await race(15_000);
  }

  // 4) last attempt: fresh page, dismiss, click immediately
  if (!download) {
    log("retrying with fresh page load...");
    await page.goto(LINK, { waitUntil: "domcontentloaded", timeout: NAV_TIMEOUT });
    await page.waitForTimeout(5000);
    await dismissConsent();
    await tryClickDownload();
    download = await race(30_000);
  }

  if (download) {
    download.on("failure", (e) => log(`download failed: ${e}`));
    const failure = await download.failure();
    if (failure) throw new Error(`download failed: ${failure}`);
    await download.saveAs(OUT);
    const size = fs.statSync(OUT).size;
    log(`SAVED ${OUT} (${size} bytes) filename=${download.suggestedFilename()}`);
    if (size === 0) throw new Error("downloaded file is empty");
  } else {
    throw new Error("no download event captured");
  }
} catch (err) {
  errorMsg = err.message;
  console.error(`ERROR: ${errorMsg}`);
  writeDiagnostics(errorMsg);
  await new Promise((r) => setTimeout(r, 500)); // let diagnostics flush
  await browser.close();
  process.exit(1);
}

fs.writeFileSync("netlog.txt", netLog.join("\n"));
await browser.close();
