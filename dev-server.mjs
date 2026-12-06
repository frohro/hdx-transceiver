import http from 'node:http';

const port = Number(process.env.PORT) || 3000;
const server = http.createServer((_req, res) => {
  res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
  res.end(
    '<!doctype html><html><body><h2>HDX Transceiver Workspace</h2><p>Gateware &amp; Firmware project (no web UI).</p></body></html>'
  );
});

server.listen(port, '0.0.0.0', () => {
  console.log(`Dev server listening on http://0.0.0.0:${port}`);
});
