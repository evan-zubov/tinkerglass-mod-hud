// SPDX-License-Identifier: AGPL-3.0-or-later
// Build the production routines without Android headers or DJI libraries.
import { readFileSync, writeFileSync, mkdtempSync, rmSync } from "node:fs";
import { execFileSync } from "node:child_process";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const sanitize = process.env.HUD_SANITIZE === "1"
    ? ["-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"] : [];
const root = fileURLToPath(new URL("..", import.meta.url));
const src = readFileSync(join(root, "pitch_ladder.c"), "utf8").replaceAll("\r\n", "\n");
function section(begin, end) {
    const i = src.indexOf(begin), j = src.indexOf(end, i);
    if (i < 0 || j < 0) throw Error("Missing section " + begin);
    return src.slice(i, j);
}

// Host-only reference model. No device, HAL or firmware dependency.
const split = section("/* Text centred at", "/* ---- the overlay card")
    .replace("/* The aircraft's pitch", "if (layer != 2) { /* The aircraft's pitch")
    .replace("/* the fixed flight-path", "} if (layer != 1) { /* the fixed flight-path")
    .replace("if (clear_bits) memcpy", "} if (clear_bits) memcpy");
const code = [
    "#include <stdint.h>\n#include <stdlib.h>\n#include <stdio.h>\n#include <string.h>\n#include <math.h>",
    '#include "tg_evan_zubov_hud_contract.h"',
    section("#define CARD_W", "#define CARD_X"),
    section("enum { SPEED_UNIT_KMH", "/* Raw camera/aspect"),
    section("/* ---- the picture", "/* The goggles' own OSD face"),
    "static int layer;", split,
    `
static uint32_t px[3][CARD_H*CARD_W];
static uint64_t bits[3][CARD_H], prev[3][3][CARD_H];
int main(void) {
    for (int i=1;i<256;i++) g_recip_a[i]=(1u<<24)/i;
    g_tint=TINT_GREEN;
    for (int opacity=100;opacity>=50;opacity-=50) {
        long long changed=0, overlap=0, bytes[3]={0},visible=0;
        int worst=0;
        for (int n=-3;n<100;n++) {
            float u=n*.17f;
            tape_view tv={.speed_ok=1,.speed=20+u,.alt_ok=1,.alt=12+u,.alt_d100=1200,.hdg_ok=1,.hdg=139+u};
            for (layer=0;layer<3;layer++) {
                render(px[layer],5*sinf(u),20*cosf(u),PROJ_O4_169,0,30,50,opacity,1,1,72,48,&tv,bits[layer]);
                for (int y=0;y<CARD_H;y++) {
                    uint64_t *old=&prev[layer][(n+3)%3][y];
                    if(n>=0)bytes[layer]+=64*__builtin_popcountll(*old|bits[layer][y]);
                    *old=bits[layer][y];
                }
            }
            if(n<0)continue;
            for(int i=0;i<CARD_H*CARD_W;i++){
                uint32_t p=px[1][i],s=px[2][i],ref=px[0][i];
                visible+=!!(ref>>24);
                overlap+=!!(p>>24)&&!!(s>>24);
                if(s>>24)blend_pixel(&p,(s>>16)&255,(s>>8)&255,s&255,s>>24);
                if(p!=ref){
                    changed++;
                    for(int k=0;k<32;k+=8){
                        int d=abs((int)((p>>k)&255)-(int)((ref>>k)&255));
                        if(d>worst)worst=d;
                    }
                }
            }
        }
        printf("opacity=%d visible=%lld overlap=%lld changed=%lld max_error=%d bytes/frame=%lld vs %lld+%lld\\n",
            opacity,visible,overlap,changed,worst,bytes[0]/100,bytes[1]/100,bytes[2]/100);
        if(!visible||!overlap||!bytes[1]||!bytes[2])return 1;
    }
}
`
].join("\n");
const dir=mkdtempSync(join(tmpdir(),"hud-layers-"));
try {
    const file=join(dir,"layers.c"), exe=join(dir,"layers.exe");
    writeFileSync(file,code);
    execFileSync(process.env.CC || "gcc",[...sanitize, "-O2","-std=gnu11","-I",join(root,"gen"),file,"-lm","-o",exe],{stdio:"inherit"});
    execFileSync(exe,[],{stdio:"inherit"});
} finally {
    rmSync(dir,{recursive:true,force:true});
}
