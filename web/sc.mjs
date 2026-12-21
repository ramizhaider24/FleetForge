import { chromium } from "@playwright/test";
const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: 1200, height: 900 } });
await p.goto("http://127.0.0.1:8765/showcase/index.html"); await p.waitForTimeout(1500);
await p.screenshot({ path: "/tmp/showcase.png", fullPage: false }); const errs=[]; p.on("pageerror",e=>errs.push(String(e)));
console.log(await p.evaluate(()=>document.body.scrollWidth<=innerWidth+1)); await b.close();
