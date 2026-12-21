// Not part of the test suite: `npx playwright test -c playwright.shots.config.ts` captures documentation screenshots from the live app.
import { expect, test } from "@playwright/test";
const out = "../docs/screenshots";
test("capture views", async ({ page }) => {
  await page.setViewportSize({ width: 1440, height: 900 });
  await page.goto("/"); await expect(page.getByTestId("conn")).toContainText("connected");
  await page.getByLabel("Scenario").selectOption("intersection_conflicts");
  await page.getByRole("button", { name: "+50" }).click(); await page.getByRole("button", { name: "+50" }).click();
  await page.getByTestId("fleet-canvas").focus(); await page.keyboard.press("ArrowRight"); await page.waitForTimeout(400);
  await page.screenshot({ path: `${out}/live-simulator.png` });
  await page.getByRole("button", { name: "Dark" }).click(); await page.screenshot({ path: `${out}/live-simulator-dark.png` });
  await page.getByRole("button", { name: "Dark" }).click();
  await page.getByRole("tab", { name: "Scenario editor" }).click(); await page.waitForTimeout(300); await page.screenshot({ path: `${out}/scenario-editor.png` });
  await page.getByRole("tab", { name: "Fleet ops" }).click(); await page.waitForTimeout(300); await page.screenshot({ path: `${out}/fleet-ops.png` });
  await page.getByRole("tab", { name: "Algorithm lab" }).click();
  await page.getByRole("button", { name: "Compare schedulers" }).click();
  await expect(page.getByRole("table", { name: "Lab results" })).toBeVisible({ timeout: 60000 }); await page.screenshot({ path: `${out}/algorithm-lab.png` });
  await page.getByRole("tab", { name: "Live simulator" }).click();
  await page.getByLabel("Scenario").selectOption("localization_noise");
  await page.getByRole("button", { name: "+50" }).click();
  await page.getByRole("tab", { name: "Localization & perception" }).click(); await page.waitForTimeout(500); await page.screenshot({ path: `${out}/localization-perception.png` });
  await page.getByRole("tab", { name: "Live simulator" }).click();
  await page.getByLabel("Scenario").selectOption("robot_failure_mid_task");
  await page.getByRole("tab", { name: "Failure simulation" }).click();
  for (let i = 0; i < 3; i++) await page.getByRole("button", { name: "+50" }).click();
  await page.waitForTimeout(300); await page.screenshot({ path: `${out}/failure-simulation.png` });
  await page.getByRole("tab", { name: "Benchmarks & health" }).click(); await page.waitForTimeout(800); await page.screenshot({ path: `${out}/benchmarks-health.png` });
});
