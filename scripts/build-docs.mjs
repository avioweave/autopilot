#!/usr/bin/env node
// Copies the built ESM library (dist/*.js + source maps) into docs/src/ so
// the GitHub Pages demo can import the real compiled control laws with
// plain relative ESM imports -- no bundler needed to serve it statically.
// Run `npm run build` first; this script does not build, only copies.
import { cpSync, existsSync, mkdirSync, readdirSync } from 'node:fs';
import { join } from 'node:path';

const root = new URL('..', import.meta.url).pathname;
const distDir = join(root, 'dist');
const docsSrcDir = join(root, 'docs', 'src');

if (!existsSync(distDir)) {
  console.error('dist/ not found -- run `npm run build` first.');
  process.exit(1);
}

mkdirSync(docsSrcDir, { recursive: true });

let copied = 0;
for (const name of readdirSync(distDir)) {
  if (name.endsWith('.js') || name.endsWith('.js.map')) {
    cpSync(join(distDir, name), join(docsSrcDir, name));
    copied += 1;
  }
}

console.log(`Copied ${copied} file(s) from dist/ to docs/src/.`);
