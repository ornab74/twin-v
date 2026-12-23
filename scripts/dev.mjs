import http from 'node:http';
import { createReadStream } from 'node:fs';
import { mkdir, writeFile, stat } from 'node:fs/promises';
import { resolve, extname, sep } from 'node:path';

const root = resolve('dist');
const output = resolve('recordings/raw');
const args = process.argv.slice(2);
const pi = args.indexOf('--port');
const port = Number(pi >= 0 ? args[pi + 1] : process.env.PORT || 5173);
const types = { '.html':'text/html; charset=utf-8', '.css':'text/css; charset=utf-8', '.js':'text/javascript; charset=utf-8', '.json':'application/json', '.svg':'image/svg+xml', '.png':'image/png', '.txt':'text/plain; charset=utf-8' };
const server = http.createServer(async (req,res) => {
  try {
    const u = new URL(req.url, 'http://localhost');
    if (u.pathname === '/__capture-capability' && req.method === 'GET') {
      res.writeHead(200, {'Content-Type':'application/json','Cache-Control':'no-store'});
      res.end(JSON.stringify({localCapture:true})); return;
    }
    if (u.pathname === '/__capture' && req.method === 'POST') {
      const origin = req.headers.origin;
      const forwarded = req.headers['x-forwarded-host'];
      const expectedHosts = [req.headers.host,forwarded].filter(Boolean);
      if (origin && !expectedHosts.includes(new URL(origin).host)) {
        res.writeHead(403); res.end('Same-origin capture only'); return;
      }
      const kind = u.searchParams.get('kind') === 'json' ? 'json' : 'webm';
      const contentType = req.headers['content-type'] || '';
      if (!contentType.startsWith(kind === 'json' ? 'application/json' : 'video/webm')) {
        res.writeHead(415); res.end('Unsupported capture format'); return;
      }
      const chunks=[]; let size=0;
      for await (const chunk of req) {
        size += chunk.length;
        if(size > 150*1024*1024) { res.writeHead(413); res.end('Capture too large'); return; }
        chunks.push(chunk);
      }
      await mkdir(output,{recursive:true});
      const name = `twin-v-live-demo.${kind}`;
      await writeFile(resolve(output,name),Buffer.concat(chunks));
      res.writeHead(200,{'Content-Type':'application/json'});
      res.end(JSON.stringify({saved:name,bytes:size})); return;
    }
    if (!['GET','HEAD'].includes(req.method)) {res.writeHead(405);res.end();return;}
    const path = resolve(root, '.' + decodeURIComponent(u.pathname === '/' ? '/index.html' : u.pathname));
    if (!(path === root || path.startsWith(root + sep))) {res.writeHead(403);res.end();return;}
    let s; try {s=await stat(path);}catch {res.writeHead(404);res.end('Not found');return;}
    if(!s.isFile()){res.writeHead(404);res.end();return;}
    res.writeHead(200,{'Content-Type':types[extname(path)] || 'application/octet-stream','Cache-Control':'no-cache','X-Content-Type-Options':'nosniff'});
    if(req.method==='HEAD')res.end();else createReadStream(path).pipe(res);
  } catch (e) {res.writeHead(500);res.end('Preview request failed');console.error(e.message);}
});
server.listen(port,'0.0.0.0',()=>console.log(`Local: http://localhost:${port}/`));
