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
page.on("request", (r) => netLog.push(`REQ ${r.method()} ${r.url()}`));
page.on("response", (r) => netLog.push(`RES ${r.status()} ${r.url()}`));
page.on("console", (m) => {
  if (m.type() === "error") netLog.push(`CONSOLE-ERR ${m.text()}`);
});

// Shared waiter so a download starting at any point is caught exactly once.
const dlWait = page
  .waitForEvent("download", { timeout: 120_000 })
  .then((d) => d, () => null);

const race = (promise, ms) =>
  Promise.race([promise, new Promise((r) => setTimeout(() => r(null), ms))]);

async function tryClickDownload() {
  const selectors = [
    'button:has-text("Download")',
    'a:has-text("Download")',
    '[role="button"]:has-text("Download")',
    'button:has-text("Save")',
    'a[download]',
  ];
  for (const sel of selectors) {
    try {
      await page.click(sel, { timeout: 3000 });
      console.log(`clicked: ${sel}`);
      return true;
    } catch {
      console.log(`no match: ${sel}`);
    }
  }
  return false;
}

let download = null;
try {
  console.log(`navigating to share link...`);
  await page.goto(LINK, { waitUntil: "domcontentloaded", timeout: NAV_TIMEOUT });

  // 1) maybe the download starts automatically
  download = await race(dlWait, 10_000);

  // 2) otherwise click the download button(s)
  if (!download) {
    // give React/Vue a moment to hydrate
    await page.waitForTimeout(3000);
    if (await tryClickDownload()) {
      download = await race(dlWait, 20_000);
    }
  }

  // 3) last attempt: reload and click immediately after hydration
  if (!download) {
    console.log("retrying with fresh page load...");
    await page.goto(LINK, { waitUntil: "domcontentloaded", timeout: NAV_TIMEOUT });
    await page.waitForTimeout(5000);
    await tryClickDownload();
    download = await race(dlWait, 30_000);
  }

  if (download) {
    download.on("failure", (e) => console.log(`download failed: ${e}`));
    const failure = await download.failure();
    if (failure) throw new Error(`download failed: ${failure}`);
    await download.saveAs(OUT);
    const size = fs.statSync(OUT).size;
    console.log(`SAVED ${OUT} (${size} bytes) filename=${download.suggestedFilename()}`);
    if (size === 0) throw new Error("downloaded file is empty");
  } else {
    throw new Error("no download event captured");
  }
} catch (err) {
  console.error(`ERROR: ${err.message}`);
  try {
    const text = await page.innerText("body");
    console.log(`--- page text ---\n${text.slice(0, 3000)}\n--- end page text ---`);
    fs.writeFileSync("page-snapshot.html", await page.content());
    await page.screenshot({ path: "page-screenshot.png", fullPage: true });
  } catch (e) {
    console.error(`snapshot failed: ${e.message}`);
  }
  console.log(`--- network log ---\n${netLog.join("\n")}`);
  await browser.close();
  process.exit(1);
}

console.log(`--- network log ---\n${netLog.join("\n")}`);
await browser.close();
