#!/usr/bin/env python3
"""Exercise the actual production manual-hold gate and input-cap dispatch."""
import pathlib, subprocess, tempfile
root=pathlib.Path(__file__).resolve().parents[4]
def extract(file,name,typ):
    s=(root/file).read_text();start=s.index("static "+typ+" "+name+"(")
    i=s.index("{",start);j=i+1;d=1
    while d:
        d+=(s[j]=="{")-(s[j]=="}");j+=1
    return s[start:j]
pre=r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <errno.h>
typedef uint32_t u32;
#define READ_ONCE(x) (x)
#define PPS_USB_OP_SET 0x33
#define PPS_PROP_USB_INPUT_CURR_LIMIT 5
struct erhai_pps { bool pd9v_system_only; unsigned pd9v_user_ma; };
static unsigned pps_pd9v_icl_ma, last_value, normal_calls, hold_calls;
static int erhai_otg_fixed_pd_system_set(u32 op,u32 prop,u32 value) {
  (void)op;(void)prop;hold_calls++;last_value=value;return 0;
}
static int erhai_otg_fixed_pd_set(u32 op,u32 prop,u32 value,bool recovery) {
  (void)op;(void)prop;assert(!recovery);normal_calls++;last_value=value;return 0;
}
"""
main=r"""
int main(void) {
  unsigned n=0;
  for(int rq=0;rq<2;rq++) for(int a=0;a<2;a++) for(int th=0;th<2;th++)
  for(int cap=-1;cap<=101;cap++) for(int soc=-1;soc<=101;soc++) {
    bool want=rq && a && !th && cap>=1 && cap<=99 && soc>=15 && soc<cap;
    assert(erhai_manual_system_gate(rq,a,th,cap,soc)==want); n++;
  }
  for(int hold=0;hold<2;hold++) for(unsigned saved=500;saved<=3000;saved+=500)
  for(unsigned live=500;live<=3000;live+=500) for(unsigned req=500000;req<=3500000;req+=500000){
    struct erhai_pps p={.pd9v_system_only=hold,.pd9v_user_ma=saved};
    pps_pd9v_icl_ma=live;normal_calls=hold_calls=0;last_value=0;
    int rc=pps_pd9v_input_set(&p,PPS_USB_OP_SET,PPS_PROP_USB_INPUT_CURR_LIMIT,req);
    bool allowed=saved==live && req<=live*1000;
    assert((rc==0)==allowed);n++;
    assert(hold_calls==(unsigned)(allowed && hold));n++;
    assert(normal_calls==(unsigned)(allowed && !hold));n++;
    assert(last_value==(allowed?req:0));n++;
  }
  printf("Passed %u B10 production gate/current assertions\n",n);
}
"""
code=pre+extract("drivers/power/supply/erhai_otg_glink.c","erhai_manual_system_gate","bool")+extract("drivers/power/supply/erhai_pps.c","pps_pd9v_input_set","int")+main
with tempfile.TemporaryDirectory() as d:
    p=pathlib.Path(d);(p/"test.c").write_text(code)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(p/"test.c"),"-o",str(p/"a")],check=True)
    subprocess.run([str(p/"a")],check=True)
