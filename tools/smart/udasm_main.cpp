#include "emu.h"
#include "unspdasm.h"
#include <cstdlib>
int main(int argc,char**argv){
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,2); long n=ftell(f); rewind(f); std::vector<uint8_t> d(n); fread(d.data(),1,n,f); fclose(f);
  u32 start=strtoul(argv[2],0,16), cnt=strtoul(argv[3],0,16);
  std::vector<u16> w(cnt+8); for(u32 i=0;i<cnt+8;i++){ long b=((long)(start+i)-0x9000)*2; w[i]= b>=0&&b+1<n? d[b]|d[b+1]<<8 : 0; }
  unsp_20_disassembler dis; util::disasm_interface::data_buffer buf{w.data(),start};
  for(u32 pc=start; pc<start+cnt; ){ std::ostringstream s; u32 r=dis.disassemble(s,pc,buf,buf); u32 len=r&0xffff; if(!len) len=1;
    printf("%06X: ",pc); for(u32 k=0;k<3;k++) if(k<len) printf("%04X ",w[pc-start+k]); else printf("     "); printf(" %s\n",s.str().c_str()); pc+=len; }
}
