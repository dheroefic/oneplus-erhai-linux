#!/usr/bin/env python3
"""Extract production policy predicates and exercise them with synthetic inputs."""
import pathlib, subprocess, tempfile
root = pathlib.Path(__file__).resolve().parents[4]
def extract(file, name):
    s=(root/file).read_text()
    start=s.index("static bool "+name+"(")
    i=s.index("{",start)
    depth=1
    j=i+1
    while depth:
        depth += (s[j]=="{")-(s[j]=="}")
        j+=1
    return s[start:j]
prefix=r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t u32;
#define time_after(a,b) ((long)((b)-(a))<0)
struct erhai_pps { unsigned int pd9v_pdo_index, pd9v_confirm_samples; unsigned long pd9v_request_stamp, pd9v_last_stamp; int vbus_mv; };
"""
main=r"""
int main(void) {
  unsigned count=0;
  for(int req=0;req<2;req++) for(int old=0;old<2;old++)
    for(int soc=-1;soc<=101;soc++) {
      bool want=req && ((soc<0||soc>100)?old:(soc<=10?false:(soc>=15?true:old)));
      assert(erhai_manual_vote_next(req,old,soc)==want); count++;
    }
  for(unsigned pos=0;pos<=15;pos++) for(int v=4000;v<=11000;v+=10) {
    struct erhai_pps p={.pd9v_pdo_index=2,.pd9v_request_stamp=100,.vbus_mv=v};
    bool valid=pos==2 && v>=8500 && v<=9500;
    assert(!pps_pd9v_confirm(&p,pos<<28,100)); // stale
    assert(!pps_pd9v_confirm(&p,pos<<28,101)); // first sample
    assert(!pps_pd9v_confirm(&p,pos<<28,101)); // repeated sample
    assert(pps_pd9v_confirm(&p,pos<<28,102)==valid);
    assert(pps_pd9v_confirm(&p,pos<<28,103)==valid);
    assert(!pps_pd9v_confirm(&p,5u<<28,104)); // APDO/stale wrong object
    count+=6;
  }
  printf("Passed %u production-predicate assertions\\n",count);
}
"""
code=prefix+extract("drivers/power/supply/erhai_pps.c","pps_pd9v_confirm")+extract("drivers/power/supply/erhai_otg_glink.c","erhai_manual_vote_next")+main
with tempfile.TemporaryDirectory() as d:
    src=pathlib.Path(d)/"test.c"; exe=pathlib.Path(d)/"test"
    src.write_text(code)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-O2",str(src),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
