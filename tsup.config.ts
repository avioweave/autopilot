import { defineConfig } from 'tsup';

export default defineConfig({
  entry: ['src/index.ts', 'src/control.ts', 'src/navigator.ts', 'src/traffic.ts', 'src/residual.ts'],
  format: ['esm', 'cjs'],
  dts: true,
  clean: true,
  sourcemap: true,
  // @avioweave/geomath ships raw, unbundled TypeScript source (no dist/
  // build of its own) -- inline it into this package's output instead of
  // leaving a bare "@avioweave/geomath" import specifier in dist/*.js.
  // That bare specifier resolves fine for Node/bundler consumers (who
  // have node_modules to fall back to) but breaks the docs/ demo, which
  // serves dist's compiled output directly to the browser via a plain
  // <script type="module"> + import map with no bundler. geomath is tiny
  // and zero-dependency, so inlining it has no real downside.
  noExternal: ['@avioweave/geomath'],
});
