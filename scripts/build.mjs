import { mkdir, copyFile } from 'node:fs/promises';
import { resolve } from 'node:path';
const root = process.cwd();
await mkdir(resolve(root, 'dist/vendor'), { recursive: true });
for (const file of ['three.module.js', 'three.core.js']) {
  await copyFile(resolve(root, 'node_modules/three/build', file), resolve(root, 'dist/vendor', file));
}
await copyFile(resolve(root, 'node_modules/three/LICENSE'), resolve(root, 'dist/vendor/THREE-LICENSE.txt'));
console.log('Vendored Three.js 0.180.0. Static simulator is ready in dist/.');
