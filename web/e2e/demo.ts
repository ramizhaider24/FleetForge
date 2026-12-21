// Records a real session against the live backend (not a mock): `npx playwright test -c playwright.demo.config.ts`
import { expect, test } from "@playwright/test";
test("demo", async ({ page }) => {
  test.setTimeout(180000);
  await page.goto("/"); await expect(page.getByTestId("conn")).toContainText("connected");
  await page.getByLabel("Scenario").selectOption("intersection_conflicts");
  await page.getByLabel("Ticks per second").fill("30");
  await page.getByRole("button", { name: "Run" }).click(); await page.waitForTimeout(6000);
  const cv = page.getByTestId("fleet-canvas"); await cv.focus(); await page.keyboard.press("ArrowRight"); await page.waitForTimeout(3000);
  await page.getByRole("button", { name: "Pause" }).click();
  await page.getByLabel("Scenario").selectOption("robot_failure_mid_task"); await page.getByRole("button", { name: "Run" }).click(); await page.waitForTimeout(5000);
  await page.getByRole("tab", { name: "Failure simulation" }).click(); await cv.focus(); await page.keyboard.press("ArrowRight"); await page.keyboard.press("ArrowRight"); await page.waitForTimeout(800);
  await page.getByRole("button", { name: "Break down" }).click(); await page.waitForTimeout(6000);
  await page.getByRole("button", { name: "Repair" }).click(); await page.waitForTimeout(3000);
  await page.getByRole("tab", { name: "Algorithm lab" }).click(); await page.getByRole("button", { name: "Compare schedulers" }).click();
  await expect(page.getByRole("table", { name: "Lab results" })).toBeVisible({ timeout: 60000 }); await page.waitForTimeout(3000);
  await page.getByRole("tab", { name: "Live simulator" }).click(); await page.getByLabel("Scenario").selectOption("localization_noise"); await page.getByRole("button", { name: "Run" }).click();
  await page.getByRole("tab", { name: "Localization & perception" }).click(); await page.waitForTimeout(6000);
  await page.getByRole("tab", { name: "Benchmarks & health" }).click(); await page.waitForTimeout(4000);
});
