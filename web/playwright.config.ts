import { defineConfig } from "@playwright/test";
export default defineConfig({
  testDir: "e2e", timeout: 60000, workers: 1,
  use: { baseURL: "http://127.0.0.1:8000", screenshot: "only-on-failure" },
  webServer: { command: "cd .. && ./.venv/bin/uvicorn fleetforge_api.app:app --app-dir python --port 8000", url: "http://127.0.0.1:8000/api/health", reuseExistingServer: true, timeout: 60000 },
});
