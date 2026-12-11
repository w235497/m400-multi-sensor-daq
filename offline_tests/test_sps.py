from pathlib import Path
import subprocess,tempfile,json,re
R=Path(__file__).resolve().parents[1] / '源码';A=R/'m400_data_acquisition/application';W=Path(__file__).parent
class Bits:
 def __init__(self):self.s=''
 def u(self,v,n):self.s+=format(v,f'0{n}b')
 def ue(self,v):s=bin(v+1)[2:];self.s+='0'*(len(s)-1)+s
 def se(self,v):self.ue(2*v-1 if v>0 else -2*v)
 def end(self):
  self.s+='1';self.s+='0'*((-len(self.s))%8);raw=int(self.s,2).to_bytes(len(self.s)//8,'big');out=bytearray();zeros=0
  for x in raw:
   if zeros>=2 and x<=3:out.append(3);zeros=0
   out.append(x);zeros=zeros+1 if x==0 else 0
  return bytes([0x67])+out
def sps(w=1920,h=1088,crop=(0,0,0,4),profile=100,chroma=1,frame=1,scaling=False,poc=0):
 b=Bits();b.u(profile,8);b.u(0,8);b.u(40,8);b.ue(0)
 if profile==100:
  b.ue(chroma)
  if chroma==3:b.u(0,1)
  b.ue(0);b.ue(0);b.u(0,1);b.u(int(scaling),1)
  if scaling:
   for i in range(12 if chroma==3 else 8):
    b.u(int(i==0),1)
    if i==0:
     for j in range(16):b.se(0)
 b.ue(0);b.ue(poc)
 if poc==0:b.ue(0)
 if poc==1:b.u(0,1);b.se(0);b.se(0);b.ue(2);b.se(-1);b.se(1)
 b.ue(1);b.u(0,1);b.ue(w//16-1);b.ue(h//(16*(2-frame))-1);b.u(frame,1)
 if not frame:b.u(0,1)
 b.u(1,1);b.u(int(any(crop)),1)
 if any(crop):
  for v in crop:b.ue(v)
 b.u(0,1);return b.end()
vectors=[('high_cropped',sps(),1920,1080),('baseline',sps(640,480,(0,0,0,0),66),640,480),('high_scaling',sps(scaling=True),1920,1080),('high444',sps(640,480,(1,2,3,4),100,3),637,473),('interlaced',sps(640,480,(0,0,0,1),100,1,0),640,476),('poc1',sps(poc=1),1920,1080)]
def arr(name,data):return f'static const uint8_t {name}[]={{'+','.join(str(b) for b in data)+'};\n'
header=''.join(arr('v'+str(i),v[1]) for i,v in enumerate(vectors))
sample=(W/'官方样例首个SPS.h264').read_bytes()
starts=list(re.finditer(b'\x00\x00(?:\x00)?\x01',sample));real=[]
for i,m in enumerate(starts):
 n=sample[m.end(): starts[i+1].start() if i+1<len(starts) else len(sample)]
 if n and n[0]&31==7:real.append(n)
if real:header+=arr('real_sps',real[0])
h=r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <dji_liveview.h>
#include "core/capture_log.h"
#include "VIDEO"
VECTORS
T_DjiReturnCode DjiLiveview_Init(void){return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
T_DjiReturnCode DjiLiveview_Deinit(void){return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
T_DjiReturnCode DjiLiveview_StartH264Stream(E_DjiLiveViewCameraPosition p,E_DjiLiveViewCameraSource s,DjiLiveview_H264Callback cb){(void)p;(void)s;(void)cb;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
T_DjiReturnCode DjiLiveview_StopH264Stream(E_DjiLiveViewCameraPosition p,E_DjiLiveViewCameraSource s){(void)p;(void)s;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
static void observe(const uint8_t *p,size_t n){for(size_t i=0;i<n;i++){sps_observe_byte(p[i],1000+i,i);g_input_offset++;}}
static void send(const uint8_t*p,size_t n){for(size_t i=0;i<n;i++)h264_callback(DJI_LIVEVIEW_CAMERA_POSITION_FPV,p+i,1);}
int main(int argc,char **argv){
 assert(argc==3);assert(chdir(argv[2])==0);int mode=atoi(argv[1]);DaqVideoParameters out;
 if(mode==0){CHECKS
  uint8_t bad[]={0x67,0,0,3,4};assert(daq_h264_parse_sps(bad,sizeof(bad),&out)==-1);
  uint8_t huge[4097]={0x67};assert(daq_h264_parse_sps(huge,sizeof(huge),&out)==-1);
  assert(daq_h264_parse_sps(NULL,0,&out)==-1);
  for(size_t i=0;i<sizeof(v0);i++)(void)daq_h264_parse_sps(v0,i,&out);
 }
 if(mode==1){uint8_t fuzz[256];unsigned state=123;for(int k=0;k<100000;k++){size_t n=(unsigned)k%sizeof(fuzz);for(size_t i=0;i<n;i++){state=state*1664525u+1013904223u;fuzz[i]=state>>24;}if(n)fuzz[0]=0x67;(void)daq_h264_parse_sps(fuzz,n,&out);}}
 if(mode==2){assert(daq_log_begin(".")==0);assert(liveview_capture_start(".")==0);uint8_t prefix[]={0,0,0,1};uint8_t slice[]={0,0,1,0x65,0xAA,0,0,1,0x41,0xBB};send(prefix,sizeof(prefix));send(v0,sizeof(v0));send(slice,sizeof(slice));liveview_capture_stop();assert(g_sps.latest.valid && g_sps.latest.width==1920 && g_sps.latest.height==1080);assert(daq_log_end()==0);assert(access("capture.log",F_OK)!=0);FILE*f=fopen("video.h264","rb");assert(f);uint8_t got[1000];size_t n=fread(got,1,sizeof(got),f);fclose(f);assert(n==sizeof(prefix)+sizeof(v0)+sizeof(slice));assert(!memcmp(got,prefix,sizeof(prefix)));assert(!memcmp(got+sizeof(prefix),v0,sizeof(v0)));assert(!memcmp(got+sizeof(prefix)+sizeof(v0),slice,sizeof(slice)));}
 if(mode==3){assert(daq_log_begin(".")==0);uint8_t prefix[]={0,0,1};observe(prefix,sizeof(prefix));observe(v0,sizeof(v0));observe(prefix,sizeof(prefix));observe(v1,sizeof(v1));observe(prefix,sizeof(prefix));assert(g_sps.latest.valid&&g_sps.latest.version==2&&g_sps.latest.width==640);daq_event_error(DAQ_EVENT_FPV,DAQ_E_ALLOC,ENOMEM);assert(daq_log_end()==0);}
 if(mode==4){assert(daq_log_begin(".")==0);uint8_t prefix[]={0,0,1};uint8_t invalid[]={0x67,0xFF};observe(prefix,sizeof(prefix));observe(invalid,sizeof(invalid));observe(prefix,sizeof(prefix));assert(!g_sps.latest.valid);observe(v0,sizeof(v0));observe(prefix,sizeof(prefix));assert(g_sps.latest.valid&&g_sps.latest.width==1920);assert(daq_log_end()==0);}
 if(mode==5){assert(daq_log_begin(".")==0);uint8_t prefix[]={0,0,1},header=0x67,value=0xAA;observe(prefix,sizeof(prefix));observe(&header,1);for(int i=0;i<5000;i++)observe(&value,1);observe(prefix,sizeof(prefix));assert(!g_sps.latest.valid&&g_sps.len==4096);assert(daq_log_end()==0);}
 puts("PASS");return 0;
}
'''.replace('VIDEO',str(A/'capture/liveview_capture.c')).replace('VECTORS',header)
checks=''
for i,(name,data,w,hh) in enumerate(vectors):checks+=f'assert(daq_h264_parse_sps(v{i},sizeof(v{i}),&out)==0 && out.width=={w} && out.height=={hh});\n'
if real:checks+='assert(daq_h264_parse_sps(real_sps,sizeof(real_sps),&out)==0);printf("sample_SPS=%ux%u profile=%u level=%u\\n",out.width,out.height,out.profile_idc,out.level_idc);'
h=h.replace('CHECKS',checks)
results=[]
with tempfile.TemporaryDirectory(prefix='m400-sps-') as td:
 t=Path(td);(t/'test.c').write_text(h)
 cmd=['clang','-std=gnu99','-Wall','-Wextra','-Werror','-pthread','-fsanitize=address,undefined','-g','-I'+str(A),'-I'+str(R/'psdk_lib/include'),str(t/'test.c'),str(A/'capture/capture_health.c')]+[str(A/'core'/f) for f in ['capture_events.c','capture_io.c','capture_log.c','h264_sps.c']]+['-o',str(t/'test')]
 p=subprocess.run(cmd,capture_output=True,text=True);assert p.returncode==0,p.stderr
 for i,name in enumerate(['SPS_profiles_crop_scaling_interlace_real_sample','100000_malformed_inputs_sanitizers','one_byte_callbacks_byte_exact_video','SPS_parameter_change_and_error_snapshot','malformed_SPS_then_recovery','oversized_SPS_bounded']):
  d=t/name;d.mkdir();p=subprocess.run([str(t/'test'),str(i),str(d)],capture_output=True,text=True,timeout=30);assert p.returncode==0,(name,p.stdout,p.stderr)
  log=(d/'capture.log').read_text() if (d/'capture.log').exists() else ''
  if i==3:assert 'sps_valid=1 sps_version=2 sps_id=0 width=640 height=480' in log
  if i in (4,5):assert 'event=SPS_PARSE_FAILED ' in log
  results.append({'name':name,'stdout':p.stdout,'stderr':p.stderr});print('PASS',name,p.stdout.strip())
(W/'sps-tests.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
