import { expect, test } from "@playwright/test";

test.beforeEach(async ({ page }) => { await page.goto("/"); await expect(page.getByTestId("conn")).toContainText("connected"); });

test("loads, steps the engine and shows metrics", async ({ page }) => {
  await page.getByRole("button", { name: "+50" }).click();
  await expect(page.getByTestId("m-Tick")).not.toHaveText("0");
  await expect(page.getByTestId("fleet-canvas")).toBeVisible();
});

test("scenario switch loads a multi-robot fleet", async ({ page }) => {
  await page.getByLabel("Scenario").selectOption("intersection_conflicts");
  await page.getByRole("button", { name: "+50" }).click();
  await expect(page.getByRole("table", { name: "Robots" }).or(page.getByLabel("Metrics"))).toBeVisible();
  await page.getByRole("button", { name: "Run" }).click();
  await expect(page.getByRole("button", { name: "Pause" })).toBeVisible();
  await page.getByRole("button", { name: "Pause" }).click();
  await expect(page.getByTestId("m-Collisions")).toHaveText("0");
});

test("keyboard navigation selects robots on the canvas", async ({ page }) => {
  await page.getByLabel("Scenario").selectOption("intersection_conflicts");
  await page.getByRole("button", { name: "Step", exact: true }).click();
  await page.getByTestId("fleet-canvas").focus();
  await page.keyboard.press("ArrowRight");
  await expect(page.getByText("Robot", { exact: true }).first()).toBeVisible();
  await expect(page.getByText("Localization error")).toBeVisible();
});

test("fleet ops: submit valid order, reject rack cell", async ({ page }) => {
  await page.getByRole("tab", { name: "Fleet ops" }).click();
  await page.getByRole("button", { name: "Submit order" }).click();
  await expect(page.getByRole("status")).toContainText("queued");
  await page.getByLabel("Pickup cell").fill("5,3");
  await page.getByRole("button", { name: "Submit order" }).click();
  await expect(page.getByRole("status")).toContainText("Rejected");
});

test("failure simulation breaks a robot", async ({ page }) => {
  await page.getByLabel("Scenario").selectOption("robot_failure_mid_task");
  await page.getByRole("tab", { name: "Failure simulation" }).click();
  await page.getByRole("button", { name: "+50" }).click();
  const cv = page.getByTestId("fleet-canvas"); await cv.focus(); await page.keyboard.press("ArrowRight");
  await page.getByRole("button", { name: "Break down" }).click();
  await expect(page.getByRole("status")).toContainText("failed");
});

test("algorithm lab compares schedulers", async ({ page }) => {
  await page.getByRole("tab", { name: "Algorithm lab" }).click();
  await page.getByRole("button", { name: "Compare schedulers" }).click();
  await expect(page.getByRole("table", { name: "Lab results" })).toContainText("hungarian", { timeout: 40000 });
});

test("benchmarks & health tab reports ok and prometheus", async ({ page }) => {
  await page.getByRole("tab", { name: "Benchmarks & health" }).click();
  await expect(page.getByTestId("health")).toHaveText("ok");
  await expect(page.getByText("alive", { exact: true })).toBeVisible();
  await page.getByText("Raw Prometheus /metrics").click();
  await expect(page.getByText("fleetforge_engine_up 1")).toBeVisible();
});

test("dark mode toggle and mobile layout", async ({ page }) => {
  await page.getByRole("button", { name: "Dark" }).click();
  await expect(page.locator("html")).toHaveAttribute("data-theme", "dark");
  await page.setViewportSize({ width: 390, height: 800 });
  await expect(page.getByTestId("fleet-canvas")).toBeVisible();
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth + 1)).toBeTruthy();
});
