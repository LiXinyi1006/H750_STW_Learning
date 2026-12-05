const http = require("node:http");
const fs = require("node:fs/promises");
const path = require("node:path");
const { spawn } = require("node:child_process");

const files = new Map([
  ["/", ["index.html", "text/html"]],
  ["/index.html", ["index.html", "text/html"]],
  ["/styles.css", ["styles.css", "text/css"]],
  ["/app.mjs", ["app.mjs", "text/javascript"]],
  ["/protocol.mjs", ["protocol.mjs", "text/javascript"]],
  ["/demo.mjs", ["demo.mjs", "text/javascript"]]
]);
const url = "http://127.0.0.1:8765";
const server = http.createServer(async (req, res) => {
  const entry = files.get(req.url?.split("?")[0]);
  if (req.method !== "GET" || !entry) {
    res.writeHead(404).end();
    return;
  }
  try {
    const body = await fs.readFile(path.join(__dirname, entry[0]));
    res.writeHead(200, {
      "Content-Type": entry[1] + "; charset=utf-8",
      "Cache-Control": "no-store",
      "Permissions-Policy": "serial=(self)"
    }).end(body);
  } catch {
    res.writeHead(500).end("Unable to load workbench resource");
  }
});
server.on("error", (error) => {
  console.error(error.code === "EADDRINUSE" ? `Port 8765 is in use. If the workbench is open, visit ${url}.` : error.message);
  process.exitCode = 1;
});
server.listen(8765, "127.0.0.1", () => {
  console.log(`H750 workbench: ${url} (Ctrl+C to close)`);
  if (process.argv.includes("--open") && process.platform === "win32") {
    const browser = spawn("explorer.exe", [url], { stdio: "ignore", detached: true });
    browser.on("error", () => console.log(`Open ${url} in Chrome or Edge.`));
    browser.unref();
  }
});
