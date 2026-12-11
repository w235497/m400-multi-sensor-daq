from pathlib import Path
import subprocess,tempfile,json
R=Path(__file__).resolve().parents[1] / '源码';A=R/'m400_data_acquisition/application';W=Path(__file__).parent
pre=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <errno.h>
#include <unistd.h>
#include <signal.h>
#include <sys/resource.h>
#include <dji_liveview.h>
#include "core/capture_log.h"
static void *tracked;
static size_t tracked_size;
static int alloc_calls,free_calls,fail_next_alloc,fail_next_join,sdk_mode,init_calls,deinit_calls,start_calls,stop_calls;
/* Always move: verify preservation independently of the host allocator's in-place behavior. */
static void *test_realloc(void *old,size_t n) {
    alloc_calls++;
    if(fail_next_alloc) {fail_next_alloc=0;return NULL;}
    assert(old==tracked);
    void *fresh=malloc(n);assert(fresh);
    if(old) memcpy(fresh,old,tracked_size<n?tracked_size:n);
    free(old);tracked=fresh;tracked_size=n;return fresh;
}
static void test_free(void *p) {
    if(p && p==tracked) {tracked=NULL;tracked_size=0;free_calls++;}
    free(p);
}
static int test_join(pthread_t t,void **r) {
    if(fail_next_join) {fail_next_join=0;return EINVAL;}
    return pthread_join(t,r);
}
#define realloc test_realloc
#define free test_free
#define pthread_join test_join
'''
post=r'''
#undef realloc
#undef free
#undef pthread_join
T_DjiReturnCode DjiLiveview_Init(void) {init_calls++;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
T_DjiReturnCode DjiLiveview_Deinit(void) {deinit_calls++;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
T_DjiReturnCode DjiLiveview_StartH264Stream(E_DjiLiveViewCameraPosition p,E_DjiLiveViewCameraSource s,DjiLiveview_H264Callback cb) {
 (void)p;(void)s;start_calls++;
 if(sdk_mode==1)return DJI_ERROR_SYSTEM_MODULE_CODE_SYSTEM_ERROR;
 if(sdk_mode==2) {uint8_t data[]={0,0,1,0x65,0xAA,0,0,1,0x41,0xBB};cb(p,data,sizeof(data));}
 return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}
T_DjiReturnCode DjiLiveview_StopH264Stream(E_DjiLiveViewCameraPosition p,E_DjiLiveViewCameraSource s) {
 (void)p;(void)s;stop_calls++;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
}
static void pattern(unsigned char *p,size_t n,unsigned char v) {memset(p,v,n);}
static void check_bytes(const unsigned char *p,size_t n,unsigned char v) {for(size_t i=0;i<n;i++)assert(p[i]==v);}
static void check_empty(void) {assert(!tracked && !g_frame_buf && !g_frame_capacity && !g_frame_len && !g_session_open && !g_writer_started);}
int main(int argc,char **argv) {
 assert(argc==3);int m=atoi(argv[1]);assert(chdir(argv[2])==0);
 daq_events_reset();assert(daq_log_begin(".")==0);
 unsigned char *src=malloc(FRAME_MAX_BYTES);assert(src);pattern(src,FRAME_MAX_BYTES,0xA5);
 if(m==0) {
  assert(frame_reserve(FRAME_INITIAL_BYTES)==0);assert(g_frame_capacity==FRAME_INITIAL_BYTES && alloc_calls==1);
  frame_append(src,100,123);frame_append(src,100,456);
  assert(g_frame_len==200 && g_frame_first_ts==123 && alloc_calls==1);check_bytes(g_frame_buf,200,0xA5);
 }
 if(m==1) {
  frame_append(src,FRAME_INITIAL_BYTES,123);void *old=g_frame_buf;
  frame_append(src,1,456);assert(g_frame_buf!=old && g_frame_capacity==2*FRAME_INITIAL_BYTES && g_frame_len==FRAME_INITIAL_BYTES+1);
  check_bytes(g_frame_buf,g_frame_len,0xA5);assert(g_frame_first_ts==123 && !g_output_failed);
 }
 if(m==2) {
  frame_append(src,FRAME_INITIAL_BYTES,123);frame_append(src,FRAME_INITIAL_BYTES,456);frame_append(src,1,789);
  assert(g_frame_capacity==FRAME_MAX_BYTES && g_frame_len==2*FRAME_INITIAL_BYTES+1 && alloc_calls==3);
  check_bytes(g_frame_buf,g_frame_len,0xA5);assert(g_frame_first_ts==123 && !g_output_failed);
 }
 if(m==3) {
  frame_append(src,FRAME_MAX_BYTES,123);assert(g_frame_capacity==FRAME_MAX_BYTES && g_frame_len==FRAME_MAX_BYTES);
  check_bytes(g_frame_buf,g_frame_len,0xA5);assert(!g_output_failed);
 }
 if(m==4) {
  frame_append(src,FRAME_MAX_BYTES,123);void *old=g_frame_buf;int calls=alloc_calls;
  frame_append(src,1,456);assert(g_output_failed && g_q.failed && g_q.stopped && g_frame_buf==old && alloc_calls==calls && g_frame_len==FRAME_MAX_BYTES);
  check_bytes(g_frame_buf,g_frame_len,0xA5);
 }
 if(m==5) {
  frame_append(src,10,123);void *old=g_frame_buf;
  frame_append(src,SIZE_MAX,456);assert(g_output_failed && g_frame_buf==old && g_frame_len==10);check_bytes(g_frame_buf,10,0xA5);
 }
 if(m==6) {
  frame_append(src,FRAME_INITIAL_BYTES,123);void *old=g_frame_buf;fail_next_alloc=1;
  frame_append(src,1,456);assert(g_output_failed && g_frame_buf==old && g_frame_capacity==FRAME_INITIAL_BYTES && g_frame_len==FRAME_INITIAL_BYTES);
  check_bytes(g_frame_buf,g_frame_len,0xA5);assert(g_frame_first_ts==123);
 }
 if(m==7) {
  frame_append(NULL,0,123);assert(!g_output_failed && alloc_calls==0);
  frame_append(NULL,1,123);assert(g_output_failed && !g_frame_buf && !g_frame_len);
 }
 if(m==8) {
  frame_append(src,FRAME_INITIAL_BYTES+1,123);void *old=g_frame_buf;int calls=alloc_calls;
  g_fp_h264=tmpfile();g_fp_csv=tmpfile();assert(g_fp_h264 && g_fp_csv);g_frame_had_idr=1;flush_frame();
  assert(!g_output_failed && g_frame_len==0 && g_frame_seq==1 && g_frame_offset==FRAME_INITIAL_BYTES+1 && g_frame_buf==old);
  rewind(g_fp_h264);unsigned char *got=malloc(FRAME_INITIAL_BYTES+1);assert(got);
  assert(fread(got,1,FRAME_INITIAL_BYTES+1,g_fp_h264)==FRAME_INITIAL_BYTES+1);check_bytes(got,FRAME_INITIAL_BYTES+1,0xA5);free(got);
  rewind(g_fp_csv);char row[128];assert(fgets(row,sizeof(row),g_fp_csv));assert(!strcmp(row,"0,123,0,8388609,1\n"));
  frame_append(src,4,999);assert(alloc_calls==calls && g_frame_first_ts==999);
  daq_file_close(&g_fp_h264,DAQ_EVENT_FPV);daq_file_close(&g_fp_csv,DAQ_EVENT_FPV);
 }
 if(m==9) {
  frame_append(src,100,123);g_fp_h264=tmpfile();g_fp_csv=tmpfile();assert(g_fp_h264&&g_fp_csv);
  signal(SIGXFSZ,SIG_IGN);struct rlimit lim;assert(getrlimit(RLIMIT_FSIZE,&lim)==0);struct rlimit zero=lim;zero.rlim_cur=0;assert(setrlimit(RLIMIT_FSIZE,&zero)==0);
  flush_frame();assert(setrlimit(RLIMIT_FSIZE,&lim)==0);assert(g_output_failed && g_frame_seq==0);
  size_t n=g_frame_len;frame_append(src,4,999);assert(n==g_frame_len);
  daq_file_close(&g_fp_h264,DAQ_EVENT_FPV);daq_file_close(&g_fp_csv,DAQ_EVENT_FPV);
 }
 if(m==10) {
  for(int i=0;i<2;i++) {assert(liveview_capture_start(".")==0);assert(g_frame_capacity==FRAME_INITIAL_BYTES);liveview_capture_stop();check_empty();}
  assert(init_calls==2 && deinit_calls==2 && start_calls==2 && stop_calls==2 && free_calls==2);
 }
 if(m==11) {
  fail_next_alloc=1;assert(liveview_capture_start(".")==-1);check_empty();assert(init_calls==0 && free_calls==0 && access("video.h264",F_OK)!=0);
 }
 if(m==12) {
  sdk_mode=1;assert(liveview_capture_start(".")==-1);check_empty();assert(init_calls==1 && stop_calls==1 && deinit_calls==1 && free_calls==1);
 }
 if(m==13) {
  sdk_mode=2;assert(liveview_capture_start(".")==0);liveview_capture_stop();check_empty();
  unsigned char expected[]={0,0,1,0x65,0xAA,0,0,1,0x41,0xBB},got[10];FILE *f=fopen("video.h264","rb");assert(f);
  assert(fread(got,1,10,f)==10 && !memcmp(expected,got,10));assert(fgetc(f)==EOF);fclose(f);
 }
 if(m==14) {
  assert(liveview_capture_start(".")==0);void *old=g_frame_buf;fail_next_join=1;
  liveview_capture_stop();assert(g_session_open && g_writer_started && g_frame_buf==old && free_calls==0);
  assert(liveview_capture_start(".")==-1);
  liveview_capture_stop();check_empty();assert(free_calls==1);
 }
 if(m==15) {
  uint8_t bytes[]={0,0,0,1,0x65,0xAA,0,0,1,0x41,0xBB};
  g_fp_h264=tmpfile();g_fp_csv=tmpfile();assert(g_fp_h264&&g_fp_csv);
  for(size_t i=0;i<sizeof(bytes);i++)process_byte(bytes[i],100+i);
  flush_frame();rewind(g_fp_h264);unsigned char got[sizeof(bytes)];assert(fread(got,1,sizeof(got),g_fp_h264)==sizeof(got));assert(!memcmp(got,bytes,sizeof(got)));
  assert(g_frame_seq==2 && !g_output_failed);
  daq_file_close(&g_fp_h264,DAQ_EVENT_FPV);daq_file_close(&g_fp_csv,DAQ_EVENT_FPV);
 }
 frame_release();assert(!tracked && !g_frame_capacity && !g_frame_len);frame_release();free(src);
 assert(daq_events_flush(1)==0);assert(daq_log_end()==0);puts("PASS");return 0;
}
'''
names=['initial_and_no_growth','8_to16_preserves_all_bytes_and_time','8_to16_to32_moves_preserve_bytes','exact32MiB_allowed','over32MiB_stops_before_copy','size_t_wrap_rejected','realloc_failure_preserves_old_buffer','zero_and_null_input','flush_reuses_capacity_and_real_files','actual_write_failure_stops_later_append','repeat_start_stop_releases','initial_alloc_failure_cleanup','SDK_start_failure_cleanup','synchronous_callback_byte_readback','join_failure_preserves_buffer_and_blocks_restart','NAL_start_codes_across_bytes']
results=[]
with tempfile.TemporaryDirectory(prefix='m400-video-grow-') as td:
 t=Path(td);c=t/'test.c';c.write_text(pre+'\n#include "'+str(A/'capture/liveview_capture.c')+'"\n'+post)
 cmd=['clang','-std=gnu99','-Wall','-Wextra','-Werror','-pthread','-fsanitize=address,undefined','-g','-I'+str(A),'-I'+str(R/'psdk_lib/include'),str(c),str(A/'capture/capture_health.c')]+[str(A/'core'/f) for f in ['capture_events.c','capture_io.c','capture_log.c','h264_sps.c']]+['-o',str(t/'test')]
 p=subprocess.run(cmd,capture_output=True,text=True);assert p.returncode==0,p.stderr
 for i,name in enumerate(names):
  case=t/name;case.mkdir();p=subprocess.run([str(t/'test'),str(i),str(case)],capture_output=True,text=True)
  assert p.returncode==0,(i,name,p.stdout,p.stderr)
  log=(case/'capture.log').read_text() if (case/'capture.log').exists() else ''
  if i in [0,1,2,3,8,10,13,15]:assert not log,(name,log)
  if i in [4,5,7]:assert 'FRAME_LIMIT' in log
  if i in [6,11]:assert 'ALLOC_FAILED' in log
  if i==12:assert 'STREAM_START_FAILED' in log
  if i==14:assert 'THREAD_JOIN_FAILED' in log
  results.append({'test':name,'exit':p.returncode,'stderr':p.stderr,'log':log});print('PASS',i+1,name)
(W/'video-regression.json').write_text(json.dumps({'groups':len(results),'tests':results,'sanitizers':'AddressSanitizer and UndefinedBehaviorSanitizer','SDK':'all4 Liveview entry points stubbed; no hardware or real SDK calls','temporary_files':'removed'},ensure_ascii=False,indent=2))
print('16 groups passed; sanitizer checks clean; temporary binaries and data removed')
