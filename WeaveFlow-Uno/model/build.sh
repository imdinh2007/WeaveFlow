#!/bin/sh
set -eu
cd "$(dirname "$0")"
# npm install --no-save three@0.174.0 esbuild@0.28.2
node -e 'require("esbuild").buildSync({entryPoints:["bench.js"],bundle:true,minify:true,outfile:"bundle.tmp",nodePaths:(process.env.NODE_PATH||"").split(":")})'
python3 - <<'PY'
import pathlib,base64
P=pathlib.Path
js=P('bundle.tmp').read_text().replace('</script','<\\/script')
for name in ['uno','rc']:
 js=js.replace('PHOTO_'+name,base64.b64encode(P(name+'.png').read_bytes()).decode())
js=js.replace('PHOTO_v1246',base64.b64encode(P('v1246.jpg').read_bytes()).decode())
P('../wiring-3d.html').write_text(P('frame.html').read_text().replace('/*BUNDLE*/',js))
P('../breadboard.html').write_text(P('frame.html').read_text().replace('<body>','<body data-starter>').replace('/*BUNDLE*/',js))
P('bundle.tmp').unlink()
PY
