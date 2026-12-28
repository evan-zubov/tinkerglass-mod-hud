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
static void region_stats(const uint32_t *p, int *head, int *side, long long *head_sum) {
    int h=0, sd=0; long long hs=0;
    for (int y=0;y<CARD_H;y++) for (int x=0;x<CARD_W;x++) {
        unsigned a=p[(size_t)y*CARD_W+x]>>24;
        if (!a) continue;
        if (y<180) { h++; hs+=a; }
        if (y>=300 && y<=350 && (x<220 || x>800)) sd++;
    }
    *head=h; *side=sd; *head_sum=hs;
}
int main(void) {
    for (int i=1;i<256;i++) g_recip_a[i]=(1u<<24)/i;
    g_tint=TINT_GREEN;
    const int all_tapes=HUD_SPEED|HUD_ALT|HUD_HDG;
    const tape_anim full_anim={.hidden=0,.fade=1.f};
    for (int opacity=100;opacity>=50;opacity-=50) {
        long long changed=0, overlap=0, bytes[3]={0},visible=0;
        int worst=0;
        for (int n=-3;n<100;n++) {
            float u=n*.17f;
            tape_view tv={.speed_ok=1,.speed=20+u,.alt_ok=1,.alt=12+u,.alt_d100=1200,.hdg_ok=1,.hdg=139+u};
            for (layer=0;layer<3;layer++) {
                render(px[layer],5*sinf(u),20*cosf(u),PROJ_O4_169,0,30,50,opacity,1,1,72,48,&tv,all_tapes,&full_anim,bits[layer]);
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
    {
        uint32_t p0=0,p1=0,p2=0,p3=0;
        canvas c0={&p0,1,1,0,0,1.f}, c1={&p1,1,1,0,0,0.5f};
        canvas c2={&p2,1,1,-1,0,1.f}, c3={&p3,1,1,0,0,1.f};
        plot_pixel(&c0,0,0,10,20,30,200);
        plot_pixel(&c1,0,0,10,20,30,200);
        plot_pixel(&c2,1,0,10,20,30,200);
        plot_pixel(&c3,1,0,10,20,30,200);
        if(p0!=((200u<<24)|(10u<<16)|(20u<<8)|30u))return 2;
        if(p1!=((100u<<24)|(10u<<16)|(20u<<8)|30u))return 3;
        if(p2!=p0||p3)return 4;
        uint32_t f0=0,f1=0;
        canvas cf0={&f0,1,1,0,0,1.f}, cf1={&f1,1,1,0,0,0.5f};
        fill_run(&cf0,0,0,1,10,20,30,200);
        fill_run(&cf1,0,0,1,10,20,30,200);
        if(f0!=p0||f1!=p1)return 5;
    }
    {
        static uint32_t ta[CARD_H*CARD_W],tb[CARD_H*CARD_W],tf[CARD_H*CARD_W];
        memset(ta,0,sizeof ta); memset(tb,0,sizeof tb); memset(tf,0,sizeof tf);
        canvas ca={ta,CARD_W,CARD_H,0,0,1.f};
        canvas cb={tb,CARD_W,CARD_H,-100,0,1.f};
        canvas cf={tf,CARD_W,CARD_H,0,0,0.5f};
        tape_scale sc; speed_scale_for(SPEED_UNIT_KMH,&sc);
        vertical_tape(&ca,162.f,120.f,-1,0,1,42.f,&sc,"42",22.f);
        vertical_tape(&cb,162.f,120.f,-1,0,1,42.f,&sc,"42",22.f);
        vertical_tape(&cf,162.f,120.f,-1,0,1,42.f,&sc,"42",22.f);
        long long n=0;
        for (int y=0;y<CARD_H;y++) for (int x=0;x<CARD_W;x++) {
            uint32_t a=ta[(size_t)y*CARD_W+x];
            uint32_t want=x+100<CARD_W?ta[(size_t)y*CARD_W+x+100]:0;
            if(tb[(size_t)y*CARD_W+x]!=want)return 6;
            unsigned aa=a>>24,fa=tf[(size_t)y*CARD_W+x]>>24;
            if(!aa)continue;
            ++n;
            if(!fa||fa>aa)return 7;
            if((tf[(size_t)y*CARD_W+x]&0xFFFFFF)!=(a&0xFFFFFF))return 8;
        }
        if(!n)return 9;
    }
    {
        static uint32_t rpx[CARD_H*CARD_W];
        static uint64_t rbits[CARD_H];
        tape_view tv={.speed_ok=1,.speed=42.f,.speed_unit=SPEED_UNIT_KMH,.alt_ok=1,.alt=12.f,
            .alt_d100=1200,.alt_unit=ALT_UNIT_M,.hdg_ok=1,.hdg=90.f,.batt=72,.thr=48};
        const tape_anim hidden={.hidden=1,.fade=0.f};
        const tape_anim off={.hidden=0,.fade=1.f,.speed_dx=-280.f,.alt_dx=280.f,.hdg_dy=-240.f};
        const tape_anim half={.hidden=0,.fade=0.5f};
        int head,side,lit; long long hsum,fsum,halfsum;
        memset(rpx,0,sizeof rpx); memset(rbits,0,sizeof rbits);
        render(rpx,0,0,PROJ_O4_169,0,10,50,100,1,1,72,48,&tv,all_tapes,&hidden,rbits);
        region_stats(rpx,&head,&side,&hsum);
        lit=0; for(int i=0;i<CARD_H*CARD_W;i++)if(rpx[i]>>24)++lit;
        if(head||side||!lit)return 10;
        render(rpx,0,0,PROJ_O4_169,0,10,50,100,1,1,72,48,&tv,all_tapes,&off,rbits);
        region_stats(rpx,&head,&side,&hsum);
        if(head||side)return 11;
        render(rpx,0,0,PROJ_O4_169,0,10,50,100,1,1,72,48,&tv,all_tapes,&full_anim,rbits);
        region_stats(rpx,&head,&side,&fsum);
        if(!head||!side||!fsum)return 12;
        render(rpx,0,0,PROJ_O4_169,0,10,50,100,1,1,72,48,&tv,all_tapes,&half,rbits);
        region_stats(rpx,&head,&side,&halfsum);
        if(!head||!side||halfsum<=0||halfsum>=fsum*3/4||halfsum<=fsum/4)return 13;
        render(rpx,0,0,PROJ_O4_169,0,10,50,100,1,1,72,48,&tv,HUD_SPEED|HUD_ALT,&full_anim,rbits);
        region_stats(rpx,&head,&side,&fsum);
        if(head||!side)return 14;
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
