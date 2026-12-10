#include "unsp.h"
#include "gpl_ppu.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint8_t *spi; static size_t spisz;
static uint16_t ram[0x2800];
static uint16_t io[0x1000];
static uint16_t bank;
static long nlog, maxlog=200000; static long logfrom;
static unsp_t c;
static ppu_t ppu;
static uint16_t adcv=0x0C00;
#define SYSCLK 48000000ull
static const uint16_t T_CTL[8]={0x7A00,0x7A08,0x7A10,0x7A18,0x7A20,0x7A21,0x78E0,0x78E8};
static const uint16_t T_PRE[8]={0x7A02,0x7A0A,0x7A12,0x7A1A,0x7A24,0x7A25,0x78E2,0x78EA};
static const uint16_t T_CNT[8]={0x7A04,0x7A0C,0x7A14,0x7A1C,0x7A2A,0x7A2B,0x78E4,0x78EC};
static uint16_t tctl[8], tpre[8]; static uint32_t tcnt[8]; static uint64_t tacc[8], tlast;
static uint64_t tdiv(int n){ /* cpu cycles per tick (x256 fixed) */
  switch(tctl[n]&0xf){ case 0: return 2*256; case 1: return 256*256; case 2: return SYSCLK*256/32768; case 3: return SYSCLK*256/8192; case 4: return SYSCLK*256/4096; default: return 0; } }
static void timers_run(void){
  uint64_t d=c.cycles-tlast; tlast=c.cycles; if(!d) return;
  for(int n=0;n<8;n++){ if(!(tctl[n]&0x2000)) continue; uint64_t dv=tdiv(n); if(!dv) continue;
    tacc[n]+=d*256; uint64_t ticks=tacc[n]/dv; tacc[n]%=dv; if(!ticks) continue;
    uint32_t per=0x10000-tpre[n]; if(!per) per=0x10000;
    uint64_t to_of=0x10000-tcnt[n];
    if(ticks>=to_of){ tctl[n]|=0x8000; ticks-=to_of; tcnt[n]=tpre[n]+(uint32_t)(ticks%per); } else tcnt[n]+=(uint32_t)ticks; } }
static int halted; static uint16_t portc_in, portc_in_mask; static uint64_t spi0_t;
static uint16_t vstat; static uint64_t next_vb=800000; static long frames;
static uint16_t tbctl[3]; static uint64_t tbnext[3];
static uint64_t tb_period(int n){ int which=(n<<2)|(tbctl[n]&3); if(!which) return 0; return SYSCLK/(1u<<(which-1)); }
static void tb_run(void){ for(int n=0;n<3;n++){ if(!(tbctl[n]&0x2000)) continue; uint64_t p=tb_period(n); if(!p) continue; if(!tbnext[n]) tbnext[n]=c.cycles+p; while(c.cycles>=tbnext[n]){ tbctl[n]|=0x8000; tbnext[n]+=p; } } }
static void irq_update(void){
  int tb01=((tbctl[0]&0xC000)==0xC000)||((tbctl[1]&0xC000)==0xC000);
  int tb2=(tbctl[2]&0xC000)==0xC000;
  int tm=0; for(int n=0;n<8;n++) if((tctl[n]&0xC000)==0xC000) tm=1;
  unsp_set_irq(&c,UNSP_IRQ5_LINE,(vstat&io[0x062])!=0);
  unsp_set_irq(&c,UNSP_IRQ7_LINE,tb01); unsp_set_irq(&c,UNSP_IRQ6_LINE,tb2); unsp_set_irq(&c,UNSP_IRQ4_LINE,tm);
}
static int tfind(const uint16_t*t,uint32_t a){ for(int n=0;n<8;n++) if(t[n]==a) return n; return -1; }
static uint16_t dmap[2][8]; static int dlat[2]; static uint16_t dstat;
static uint16_t rd(void*u,uint32_t a); static void wr(void*u,uint32_t a,uint16_t v);
static void dma_go(int ch){
  uint16_t mode=dmap[ch][0]; uint32_t src=dmap[ch][1]|(dmap[ch][4]<<16), dst=dmap[ch][2]|(dmap[ch][5]<<16), len=dmap[ch][3]|(dmap[ch][6]<<16);
  int sd=0,dd=0; if((mode&0xa0)==0) sd=1; else if((mode&0xa0)==0x20) sd=-1; if((mode&0x50)==0) dd=1; else if((mode&0x50)==0x10) dd=-1;
  if(getenv("DMALOG")) printf("DMA%d mode=%04X src=%06X dst=%06X len=%X pc=%06X\n",ch,mode,src,dst,len,unsp_pc(&c));
  src&=0x0fffffff; len&=0x0fffffff;
  for(uint32_t i=0;i<len;i++){ uint16_t v;
    if(mode&0x1000){ v=(rd(0,src)&0xff)|(rd(0,src)<<8); i++; } else v=rd(0,src);
    src+=sd;
    if(mode&0x2000){ wr(0,dst,v&0xff); dst+=dd; wr(0,dst,v>>8);} else wr(0,dst,v);
    dst+=dd; }
  dmap[ch][0]&=0xf7; for(int k=1;k<7;k++) dmap[ch][k]=0; dlat[ch]=0; dstat|=1<<ch;
}
static uint8_t rtc[256]; static uint64_t rtc_load, rtc_load_cyc; static uint16_t rtc_rd;
static uint64_t rtc_timer(void){ return rtc_load + (c.cycles - rtc_load_cyc) * 32768 / 48000000; }
static uint8_t rtc_r(uint8_t r){
  if(r==0) return 0; if(r==1) return 1;
  if(r>=0x30&&r<=0x35) return (uint8_t)(rtc_timer()>>(8*(r-0x30)));
  return rtc[r]; }
static void rtc_w(uint8_t r,uint8_t v){ rtc[r]=v; if(getenv("RTCLOG")) printf("RTCW %02X=%02X pc=%06X\n",r,v,unsp_pc(&c));
  if(r==0x15){ uint64_t t=0; for(int k=5;k>=0;k--) t=(t<<8)|rtc[0x10+k]; rtc_load=t; rtc_load_cyc=c.cycles; } }
/* SPI flash controller */
static uint8_t fifo[64]; static int nfifo; static uint16_t rxlatch; static uint32_t faddr; static uint8_t fcmd; static int fwel; static uint8_t fstat, fcr; static int ftx;
static uint8_t flash_out(void){
  switch(fcmd){
  case 0x03: case 0x0B: { uint8_t v= faddr<spisz? spi[faddr]:0xff; faddr++; return v; }
  case 0x9F: { static const uint8_t id[3]={0xC2,0x20,0x18}; return id[(faddr++)%3]; }
  case 0x05: return (fstat&~3)|(fwel?2:0);
  case 0x15: return fcr;
  default: return 0xff; }
}
static void spifc_cmd(uint16_t v){
  uint16_t para=io[0xB42]; int rxbc=io[0xB48]&0x1ff;
  fcmd=v&0xff; nfifo=0; ftx=0;
  if(!(para&0x1000)) faddr=((io[0xB44]<<16)|io[0xB43])&0xffffff; else faddr=0;
  if(fcmd==0x06) fwel=1; if(fcmd==0x04) fwel=0;
  if((fcmd==0x20||fcmd==0xD8||fcmd==0x52)&&fwel){ uint32_t sz=fcmd==0x20?4096:fcmd==0x52?32768:65536; uint32_t b=faddr&~(sz-1); if(b+sz<=spisz) memset(spi+b,0xff,sz); fwel=0; if(getenv("SPILOG")) printf("ERASE %02X %06X\n",fcmd,b); }
  if(getenv("SPILOG")) printf("SPICMD %02X addr=%06X para=%04X rx=%d pc=%06X\n",fcmd,faddr,para,rxbc,unsp_pc(&c));
  for(int i=0;i<rxbc && nfifo<64;i++) fifo[nfifo++]=flash_out();
}
static void spifc_tx(uint16_t v){ if(fcmd==0x01){ if(ftx==0) fstat=v&0xfc; else if(ftx==1) fcr=v; ftx++; fwel=0; return; } if(fcmd==0x02&&fwel){ if(faddr<spisz) spi[faddr]&=v; faddr=(faddr&~0xff)|((faddr+1)&0xff);} }
static uint8_t fifo_pop(void){ uint8_t r=fifo[0]; if(nfifo>0){ memmove(fifo,fifo+1,63); nfifo--; } return r; }
static char qmap[0x1000];
static int quiet(uint32_t a){ return qmap[a&0xfff]; }
static uint16_t spiw(uint32_t woff){ size_t b=(size_t)woff*2 % spisz; return spi[b]|spi[b+1]<<8; }
static uint16_t rd(void*u,uint32_t a){
  if(a<0x2800) return ram[a];
  if(a>=0x7300&&a<0x7400) return ppu.pal[((a-0x7300)|((io[0x03A]&0xc)<<6))&0x3ff];
  if(a>=0x7400&&a<0x7800) return io[0x07E]==1? ppu.spr[(a-0x7400+0x400)&0x7ff] : ppu.spr[a-0x7400];
  if(a>=0x7000&&a<0x8000){ uint16_t v=io[a-0x7000];
    if(a==0x79A1 && (v&0x40)) v|=0x8080;
    if(a==0x79A2) v=adcv;
    if(a==0x780F) v=2;
    if(a==0x7B40) v=v|0x8000|(nfifo==0?0x4000:0)|1;
    if(a==0x7B46) v=rxlatch;
    if(a==0x79F4) v=1;
    if(a==0x7063) v=vstat;
    if(a==0x7072) v=0;
    if(a==0x707C) v=0x8000;
    if(a==0x7870){ uint64_t ph=c.cycles%(SYSCLK/60);  (void)ph; v|=(c.cycles-spi0_t>2000)?0x1000:0; v=(v&~portc_in_mask)|(portc_in&portc_in_mask); if(getenv("PHDBG")&&v) fprintf(stderr,"v=%X pc=%06X\n",v,unsp_pc(&c)); }
    if(a>=0x78B0&&a<=0x78B2) v=tbctl[a-0x78B0];
    if(a==0x78A1){ v=0; for(int n=0;n<3;n++) if(tbctl[n]&0x8000) v|=0x100<<n; }
    if(a==0x78A2){ timers_run(); v=0; for(int n=0;n<8;n++) if(tctl[n]&0x8000) v|=0x100<<n; }
    { int n; if((n=tfind(T_CTL,a))>=0){ timers_run(); v=tctl[n]; } else if((n=tfind(T_PRE,a))>=0) v=tpre[n]; else if((n=tfind(T_CNT,a))>=0){ timers_run(); v=(uint16_t)tcnt[n]; } }
    if(a>=0x7A80&&a<0x7A90) v=dmap[(a>>3)&1][a&7];
    if(a==0x7ABF) v=dstat;
    if(a==0x79F5) v=rtc_rd;
    if(a==0x7AF0) v=(uint16_t)((v>>8)|(v<<8));
    if(a==0x7AF1) v=(uint16_t)(((v>>4)&0x0f0f)|((v<<4)&0xf0f0));
    if(a==0x7AF3){ uint16_t r=0; for(int k=0;k<16;k++) if(v>>k&1) r|=0x8000>>k; v=r; }
    if(a==0x7819) v&=~2;
    if(quiet(a)) return v;
    if(c.cycles>=(uint64_t)logfrom && nlog++<maxlog) printf("R %04X -> %04X pc=%06X\n",a,v,unsp_pc(&c));
    return v; }
  if(a<0x9000) { if(c.cycles>=(uint64_t)logfrom && nlog++<maxlog) printf("ROMR %04X pc=%06X\n",a,unsp_pc(&c)); return 0; }
  if(a<0x200000) return spiw(a-0x9000);
  return spiw(a-0x200000+0x1f7000+(bank&0x3f)*0x200000);
}
static void wr(void*u,uint32_t a,uint16_t v){
  if(a<0x2800){ ram[a]=v; return; }
  if(a>=0x7300&&a<0x7400){ ppu.pal[((a-0x7300)|((io[0x03A]&0xc)<<6))&0x3ff]=v; return; }
  if(a>=0x7400&&a<0x7800){ if(io[0x07E]==1) ppu.spr[(a-0x7400+0x400)&0x7ff]=v; else if(io[0x07E]==0) ppu.spr[a-0x7400]=v; return; }
  if(a>=0x7000&&a<0x8000){ io[a-0x7000]=v; if(a==0x7810) bank=v;
    if(a==0x7B41) spifc_cmd(v);
    if(a>=0x7940&&a<0x7950) spi0_t=c.cycles;
    if(a==0x780C) halted=1;
    if(a==0x7063) vstat&=~v;
    if(a==0x7072){ int dst=io[0x071]&0x3ff, sz=v&0x3ff; for(int k=0;k<=sz;k++){ uint16_t d=rd(0,io[0x070]+k); if(dst+k<0x400) wr(0,0x7400+dst+k,d); } io[0x072]=0; if(io[0x062]&4) vstat|=4; }
    if(a>=0x78B0&&a<=0x78B2){ int n=a-0x78B0; if(v&0x8000) tbctl[n]=v&0x7fff; else tbctl[n]=(tbctl[n]&0x8000)|v; if(v&0x2000){ uint64_t p=tb_period(n); tbnext[n]=p?c.cycles+p:0; } }
    { int n; if((n=tfind(T_CTL,a))>=0){ timers_run(); uint16_t o=tctl[n]; if(v&0x8000) o&=0x7fff; if((v&0x2000)&&!(o&0x2000)){ tcnt[n]=tpre[n]; tacc[n]=0; } tctl[n]=(o&0x8000)|(v&0x7fff); } else if((n=tfind(T_PRE,a))>=0){ tpre[n]=v; } }
    if(a>=0x7A80&&a<0x7A90){ int ch=(a>>3)&1,o=a&7; dmap[ch][o]=v; if(o==3){ dlat[ch]=1; if(dmap[ch][0]&1) dma_go(ch);} if(o==0&&(v&1)&&dlat[ch]) dma_go(ch); }
    if(a==0x7ABF) dstat&=~v;
    if(a==0x79F3){ if(v&1) rtc_w(io[0x9F1]&0xff,io[0x9F2]&0xff); if(v&2) rtc_rd=rtc_r(io[0x9F1]&0xff); }
    if(a==0x7B45) spifc_tx(v);
    if(a==0x7B46){ uint16_t w=fifo_pop(); w|=fifo_pop()<<8; rxlatch=w; }
    if(quiet(a)) return;
    if(c.cycles>=(uint64_t)logfrom && nlog++<maxlog) printf("W %04X <- %04X pc=%06X\n",a,v,unsp_pc(&c)); return; }
  if(c.cycles>=(uint64_t)logfrom && nlog++<maxlog) printf("BADW %06X <- %04X pc=%06X\n",a,v,unsp_pc(&c));
}
static uint16_t ppurd(void*u,uint32_t a){ if(a<0x9000) return rd(u,a); return spiw(a-0x9000); }
static long fevery; static int nfr;
static void dumpframe(void){ if(getenv("SPRDUMP")){ printf("frame %d\n",nfr); for(int n=0;n<0x60;n++){ uint16_t*e=&ppu.spr[4*n]; if(e[0]) printf(" s%02d tile=%04X x=%d y=%d attr=%04X ext=%04X\n",n,e[0],(int16_t)e[1],(int16_t)e[2],e[3],ppu.spr[0x400+n]); } } if(getenv("REGDUMP")){ for(int a=0x7000;a<0x7030;a++) printf("%04X=%04X%s",a,io[a-0x7000],(a&7)==7?"\n":" "); printf("7F=%04X 42=%04X 3A=%04X 30=%04X 2A=%04X 7E=%04X\n",io[0x7F],io[0x42],io[0x3A],io[0x30],io[0x2A],io[0x7E]); } static uint32_t buf[320*240]; ppu_render(&ppu,buf,320,240); char nm[64]; sprintf(nm,"fr%04d.ppm",nfr++); FILE*o=fopen(nm,"wb"); fprintf(o,"P6 320 240 255\n"); for(int i=0;i<320*240;i++){ fputc(buf[i]>>16,o); fputc(buf[i]>>8,o); fputc(buf[i],o);} fclose(o); }
int main(int argc,char**argv){
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,2); spisz=ftell(f); rewind(f); spi=malloc(spisz); fread(spi,1,spisz,f); fclose(f);
  long steps=atol(argv[2]);
  if(getenv("LOGFROM")) logfrom=atol(getenv("LOGFROM"));
  if(getenv("QUIET")){ char*q=getenv("QUIET"); while(*q){ unsigned x=strtoul(q,&q,16); qmap[x&0xfff]=1; if(*q==',')q++; else break; } }
  if(getenv("ADCV")) adcv=strtoul(getenv("ADCV"),0,16);
  ppu.rd=ppurd; ppu.io=io; if(getenv("FRAMES")) fevery=atol(getenv("FRAMES"));
  c.rd=rd; c.wr=wr; c.numregs=16; c.iso=20; c.vectorbase=0xfff0;
  unsp_reset(&c);
  printf("reset pc=%06X\n",unsp_pc(&c));
  long trace0=getenv("TRACE")?atol(getenv("TRACE")):-1, tracen=getenv("TRACEN")?atol(getenv("TRACEN")):30; int samp=getenv("SAMPLE")!=0;
  for(long i=0;i<steps;i++){ if((i&31)==0){ timers_run(); tb_run(); if(c.cycles>=next_vb){ next_vb+=800000; vstat|=1; frames++; if(fevery&&frames%fevery==0) dumpframe(); } irq_update(); }
    if(halted){ if(c.m_sirq){ halted=0; } else { c.cycles+=64; continue; } } if(trace0>=0&&i>=trace0&&i<trace0+tracen) printf("T pc=%06X sp=%04X r1=%04X r2=%04X r3=%04X r4=%04X bp=%04X sr=%04X op=%04X\n",unsp_pc(&c),c.m_r[0],c.m_r[1],c.m_r[2],c.m_r[3],c.m_r[4],c.m_r[5],c.m_r[6],rd(0,unsp_pc(&c))); unsp_run(&c,0); if(samp&&i%1000000==0) printf("S %ld pc=%06X\n",i,unsp_pc(&c)); }
  printf("end pc=%06X bad=%u cyc=%llu\n",unsp_pc(&c),c.bad_op,(unsigned long long)c.cycles);
}
