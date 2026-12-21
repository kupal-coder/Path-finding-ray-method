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
page.on("request", (r) => {
  const u = r.url();
  if (!/build\/chunks|build\/assets|googletagmanager|google-analytics|sentry|doubleclick|cloudflareinsights|cdn-cgi/.test(u)) {
    log(`REQ ${r.method()} ${u}`);
  }
});
page.on("response", (r) => {
  const u = r.url();
  if (!/build\/chunks|build\/assets|googletagmanager|google-analytics|sentry|doubleclick|cloudflareinsights|cdn-cgi/.test(u)) {
    const ct = r.headers()["content-type"] || "";
    const cd = r.headers()["content-disposition"] || "";
    log(`RES ${r.status()} ${u} ct=${ct}${cd ? ` cd=${cd}` : ""}`);
  }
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

const norm = (s) => (s || "").trim().replace(/\s+/g, " ");

async function enumerateControls() {
  try {
    const controls = await page.$$eval("button, a, [role=button]", (els) =>
      els
        .slice(0, 80)
        .map((e) => ({
          tag: e.tagName,
          text: (e.innerText || "").trim().replace(/\s+/g, " ").slice(0, 80),
          href: e.getAttribute("href"),
        }))
        .filter((c) => c.text || c.href)
    );
    log(`--- controls ---\n${JSON.stringify(controls)}\n--- end controls ---`);
  } catch (e) {
    log(`enumerate failed: ${e.message}`);
  }
}

// Try progressively: primary CTA, generic Download, icon Download — only on
// visible elements; fall back to a JS .click() if Playwright deems the
// element unactionable.
async function clickDownloadButtons() {
  const matches = (text) =>
    text === "Download file" ||
    text === "Download" ||
    text.startsWith('Download "');

  const els = await page.$$("button, a, [role=button]");
  let tried = 0;
  for (const el of els) {
    let text = "";
    try {
      text = norm(await el.textContent());
    } catch {
      continue;
    }
    if (!matches(text)) continue;
    const visible = await el.isVisible().catch(() => false);
    log(`candidate "${text}" visible=${visible}`);
    if (!visible) continue;
    tried += 1;
    try {
      await el.click({ timeout: 6000 });
      log(`clicked (playwright): "${text}"`);
      return true;
    } catch (e) {
      log(`playwright click failed for "${text}": ${e.message.split("\n")[0]}`);
      try {
        await el.evaluate((b) => b.click());
        log(`clicked (js): "${text}"`);
        return true;
      } catch (e2) {
        log(`js click failed for "${text}": ${e2.message.split("\n")[0]}`);
      }
    }
  }
  log(`no clickable download control (tried=${tried})`);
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

  // Wait for the primary CTA so we know the app hydrated.
  try {
    await page.waitForSelector('button:text-is("Download file")', { timeout: 30000 });
    log("primary CTA present");
  } catch {
    log("primary CTA not found within 30s");
  }
  await enumerateControls();

  // Attempt 1
  if (await clickDownloadButtons()) {
    download = await race(40_000);
  }

  // Attempt 2: fresh load, click again
  if (!download) {
    log("retrying with fresh page load...");
    await page.goto(LINK, { waitUntil: "domcontentloaded", timeout: NAV_TIMEOUT });
    try {
      await page.waitForSelector('button:text-is("Download file")', { timeout: 30000 });
    } catch {}
    await page.waitForTimeout(1500);
    if (await clickDownloadButtons()) {
      download = await race(40_000);
    }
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
    throw new Error("no download event captured after clicking");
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
