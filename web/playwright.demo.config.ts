import base from "./playwright.config";
import { defineConfig } from "@playwright/test";
export default defineConfig({ ...base, testMatch: "demo.ts", outputDir: "demo-output", use: { ...base.use, viewport: { width: 1024, height: 640 }, video: { mode: "on", size: { width: 1024, height: 640 } } } });
