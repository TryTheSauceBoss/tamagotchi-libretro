#pragma once
#include <cstdint>
#include <cstdio>
#include <ostream>
#include <sstream>
#include <string>
#include <vector>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef int32_t s32; typedef int16_t s16; typedef int8_t s8; typedef uint64_t u64;
typedef uint32_t offs_t;
#define BIT(x,n) (((x)>>(n))&1)
namespace util {
template<typename... A> void stream_format(std::ostream &s, const char *f, A... a){ char b[512]; snprintf(b,sizeof b,f,a...); s<<b; }
inline void stream_format(std::ostream &s, const char *f){ s<<f; }
class disasm_interface { public:
  enum : u32 { FLAGS_MASK=0xf0000000, LENGTHMASK=0x0000ffff, SUPPORTED=0x80000000, STEP_OUT=0x40000000, STEP_OVER=0x20000000, STEP_COND=0x10000000, STEP_OVER_EXTRA_MASK=0x0f000000 };
  static constexpr u32 step_over_extra(u32 n){ return n<<24; }
  class data_buffer { public: const u16 *w; u32 base; u16 r16(offs_t pc) const { return w[pc-base]; } };
  virtual ~disasm_interface(){}
  virtual u32 opcode_alignment() const = 0;
  virtual offs_t disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params) = 0;
};
}
