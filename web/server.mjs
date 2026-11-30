import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import {fileURLToPath} from "node:url";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const PORT = Number(process.env.PORT) || 3000;

const MIME_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".ico": "image/x-icon",
};

const server = http.createServer((req, res) => {
    const reqUrl = new URL(req.url || "/", `http://${req.headers.host || "localhost"}`);
    let pathname = decodeURIComponent(reqUrl.pathname);
    if (pathname === "/") pathname = "/index.html";

    const safePath = path.normalize(path.join(__dirname, pathname));
    if (!safePath.startsWith(__dirname)) {
        res.writeHead(403, {"Content-Type": "text/plain; charset=utf-8"});
        res.end("403 Forbidden");
        return;
    }

    fs.readFile(safePath, (err, content) => {
        if (err) {
            res.writeHead(err.code === "ENOENT" ? 404 : 500, {
                "Content-Type": "text/plain; charset=utf-8",
            });
            res.end(err.code === "ENOENT" ? "404 Not Found" : "500 Internal Server Error");
            return;
        }
        const ext = path.extname(safePath).toLowerCase();
        res.writeHead(200, {
            "Content-Type": MIME_TYPES[ext] || "application/octet-stream",
            "Cache-Control": "no-store, no-cache, must-revalidate",
        });
        res.end(content);
    });
});

server.listen(PORT, "0.0.0.0", () => {
    console.log(`\n========================================================`);
    console.log(`  Robot 调参前端已启动: http://localhost:${PORT}`);
    console.log(`  按 Ctrl+C 停止服务`);
    console.log(`========================================================\n`);
});
