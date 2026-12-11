from pathlib import Path
import subprocess,tempfile,json
R=Path(__file__).resolve().parents[1] / '源码';A=R/'m400_data_acquisition/application';W=Path(__file__).parent
h=r'''
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <signal.h>
#include <sys/resource.h>
static pthread_mutex_t gate_mtx=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t gate_cond=PTHREAD_COND_INITIALIZER;
static int gate_on,gate_entered,gate_release,fail_create,fail_join;
static unsigned flush_calls, fail_flush_at;
static int test_flush(FILE *fp) {
 pthread_mutex_lock(&gate_mtx);
 flush_calls++;
 if(gate_on) {gate_entered=1;pthread_cond_broadcast(&gate_cond);while(!gate_release)pthread_cond_wait(&gate_cond,&gate_mtx);}
 int fail=fail_flush_at && flush_calls==fail_flush_at; pthread_mutex_unlock(&gate_mtx);if(fail){errno=ENOSPC;return EOF;}return fflush(fp);
}
static int test_create(pthread_t *p,const pthread_attr_t*a,void *(*fn)(void*),void *x) {
 if(fail_create){fail_create=0;return EAGAIN;}return pthread_create(p,a,fn,x);
}
static int test_join(pthread_t p,void **r) {if(fail_join){fail_join=0;return EINVAL;}return pthread_join(p,r);}
#define fflush test_flush
#define pthread_create test_create
#define pthread_join test_join
#include "CORE_LOG"
#undef fflush
#undef pthread_create
#undef pthread_join
#include "CORE_EVENTS"
static void *producer(void *x) {
 unsigned m=(unsigned)(uintptr_t)x;
 for(unsigned i=0;i<150;i++) {
  daq_event_context("concurrent",i,1000000*m+i);
  daq_event_error((DaqEventModule)m,DAQ_E_ALLOC,1000*m+i);
  daq_event_context_clear();
 }
 return NULL;
}
int main(int argc,char **argv) {
 assert(argc==3);int mode=atoi(argv[1]);assert(chdir(argv[2])==0);daq_events_reset();
 if(mode==0){assert(daq_log_begin(".")==0);assert(daq_log_end()==0);assert(access("capture.log",F_OK)!=0);}
 if(mode==1){assert(daq_log_begin(".")==0);pthread_t t[3];for(unsigned i=0;i<3;i++)assert(pthread_create(t+i,NULL,producer,(void*)(uintptr_t)i)==0);for(int i=0;i<3;i++)assert(pthread_join(t[i],NULL)==0);assert(daq_log_end()==0);for(int i=0;i<3;i++)assert(g_events[i][DAQ_E_ALLOC].count==150);}
 if(mode==2){
  gate_on=1;assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"FPV","BLOCK","n=first")==0);
  pthread_mutex_lock(&gate_mtx);while(!gate_entered)pthread_cond_wait(&gate_cond,&gate_mtx);pthread_mutex_unlock(&gate_mtx);
  for(int i=0;i<640;i++)assert(daq_log_write(DAQ_LOG_ERROR,"FPV","FULL","n=%d",i)==0);
  assert(daq_log_write(DAQ_LOG_ERROR,"FPV","OVERFLOW","n=lost")==-1 && errno==ENOBUFS);
  const char *other[]={"POSE","L3","HEALTH"};for(int m=0;m<3;m++)for(int i=0;i<128;i++)assert(daq_log_write(DAQ_LOG_ERROR,other[m],"RESERVED","n=%d",i)==0);
  assert(g_shared==512 && g_used[0]==640 && g_used[1]==128 && g_used[2]==128 && g_used[3]==128);
  pthread_mutex_lock(&gate_mtx);gate_release=1;pthread_cond_broadcast(&gate_cond);pthread_mutex_unlock(&gate_mtx);
  assert(daq_log_end()==-1);assert(!daq_log_session_open());
 }
 if(mode==3){FILE*f=fopen("capture.log","w");assert(f);fputs("DO_NOT_OVERWRITE\n",f);fclose(f);assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"L3","TEST","x=1")==0);assert(daq_log_end()==-1);}
 if(mode==4){fail_create=1;assert(daq_log_begin(".")==-1 && errno==EAGAIN);assert(!daq_log_session_open());assert(daq_log_begin(".")==0);assert(daq_log_end()==0);}
 if(mode==5){assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"FPV","TEST","x=1")==0);fail_join=1;assert(daq_log_end()==-1);assert(daq_log_session_open());assert(daq_log_begin(".")==-1 && errno==EBUSY);assert(daq_log_end()==0);}
 if(mode==6){assert(daq_log_begin(".")==0);char huge[3000];memset(huge,'x',sizeof(huge)-1);huge[sizeof(huge)-1]=0;assert(daq_log_write(DAQ_LOG_ERROR,"FPV","LONG","%s\nend",huge)==0);assert(daq_log_write(DAQ_LOG_ERROR,"BAD NAME","TEST","x")==-1);assert(daq_log_end()==0);}
 if(mode==7){assert(daq_log_begin(".")==0);DaqVideoParameters p={.valid=1,.version=3,.sps_id=0,.width=1920,.height=1080,.profile_idc=100,.level_idc=40,.source_us=77,.chunk_seq=8,.stream_offset=19};daq_event_video_parameters(&p);daq_event_context("video_writer_chunk",9,UINT64_MAX);daq_event_io_error(DAQ_EVENT_FPV,DAQ_E_VIDEO_WRITE,EIO,1234,100,17);daq_event_context_clear();assert(daq_log_end()==0);}
 if(mode==8){assert(daq_log_begin(".")==0);daq_event_condition(DAQ_EVENT_POSE,DAQ_E_ATT_STALE,1,9);assert(daq_events_flush(0)==0);assert(access("capture.log",F_OK)!=0);g_events[DAQ_EVENT_POSE][DAQ_E_ATT_STALE].since_us=event_now_us()-3000000;assert(daq_events_flush(0)==0);assert(daq_events_flush(0)==0);daq_event_condition(DAQ_EVENT_POSE,DAQ_E_ATT_STALE,0,0);assert(daq_events_flush(0)==0);assert(daq_log_end()==0);}
 if(mode==9){signal(SIGXFSZ,SIG_IGN);struct rlimit saved;assert(getrlimit(RLIMIT_FSIZE,&saved)==0);struct rlimit zero=saved;zero.rlim_cur=0;assert(setrlimit(RLIMIT_FSIZE,&zero)==0);assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"L3","DISK_FULL","x=1")==0);assert(daq_log_end()==-1);assert(!daq_log_session_open());assert(setrlimit(RLIMIT_FSIZE,&saved)==0);}

 if(mode==10){
  /* 首条先卡在刷新处，生产者仍可提交100条；随后停止必须排完尾批4条。 */
  gate_on=1;assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"FPV","FIRST","n=0")==0);
  pthread_mutex_lock(&gate_mtx);while(!gate_entered)pthread_cond_wait(&gate_cond,&gate_mtx);pthread_mutex_unlock(&gate_mtx);
  for(unsigned i=1;i<=100;i++)assert(daq_log_write(DAQ_LOG_ERROR,"POSE","BATCH","n=%u",i)==0);
  pthread_mutex_lock(&gate_mtx);gate_release=1;pthread_cond_broadcast(&gate_cond);pthread_mutex_unlock(&gate_mtx);
  assert(daq_log_end()==0);assert(flush_calls==5);
 }
 if(mode==11){
  /* 不足32条也应立即刷新，不靠end唤醒；先阻塞首次flush证明已经处理。 */
  gate_on=1;assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"L3","ONE","n=1")==0);
  pthread_mutex_lock(&gate_mtx);while(!gate_entered)pthread_cond_wait(&gate_cond,&gate_mtx);assert(flush_calls==1);gate_release=1;pthread_cond_broadcast(&gate_cond);pthread_mutex_unlock(&gate_mtx);
  assert(daq_log_end()==0);assert(flush_calls==1);
 }
 if(mode==12){
  gate_on=1;assert(daq_log_begin(".")==0);assert(daq_log_write(DAQ_LOG_ERROR,"FPV","FIRST","n=0")==0);
  pthread_mutex_lock(&gate_mtx);while(!gate_entered)pthread_cond_wait(&gate_cond,&gate_mtx);pthread_mutex_unlock(&gate_mtx);
  for(unsigned i=1;i<=100;i++)assert(daq_log_write(DAQ_LOG_ERROR,"POSE","BATCH","n=%u",i)==0);
  pthread_mutex_lock(&gate_mtx);fail_flush_at=2;gate_release=1;pthread_cond_broadcast(&gate_cond);pthread_mutex_unlock(&gate_mtx);
  assert(daq_log_end()==-1);assert(flush_calls==2 && g_unwritten==100);
 }
 printf("flush_calls=%u\\n",flush_calls);puts("PASS");return 0;
}
'''.replace('CORE_LOG',str(A/'core/capture_log.c')).replace('CORE_EVENTS',str(A/'core/capture_events.c'))
names=['normal_no_file','three_concurrent_producers_450_distinct_events','blocked_disk_reserved_shared_and_overflow','existing_file_preserved','thread_create_failure_recovery','join_failure_keeps_session','bounded_format_and_invalid_module','IO_evidence_and_SPS_snapshot','quality_debounce_and_recovery','actual_log_write_failure','101_rows_in_5_batches_fifo_and_tail','single_record_no_wait_to_fill','batch_flush_failure_counts_entire_batch_and_pending']
results=[]
with tempfile.TemporaryDirectory(prefix='m400-log-detail-') as td:
 t=Path(td);(t/'test.c').write_text(h)
 cmd=['clang','-std=gnu99','-Wall','-Wextra','-Werror','-pthread','-fsanitize=address,undefined','-g','-I'+str(A),str(t/'test.c'),'-o',str(t/'test')]
 p=subprocess.run(cmd,capture_output=True,text=True);assert p.returncode==0,p.stderr
 for i,name in enumerate(names):
  d=t/name;d.mkdir();p=subprocess.run([str(t/'test'),str(i),str(d)],capture_output=True,text=True,timeout=20);assert p.returncode==0,(name,p.stderr)
  text=(d/'capture.log').read_text() if (d/'capture.log').exists() else '';lines=text.splitlines()
  if i==1:
   assert len(lines)==450
   for m in ['FPV','POSE','L3']:assert sum('module='+m+' ' in x for x in lines)==150
   assert len({x.split('event_seq=')[1].split()[0] for x in lines})==450
   for m in range(3):
    for n in range(150):assert any(f'module={names_m} ' in x and f'data_seq={n} ' in x and f'detail=0x{1000*m+n:X} ' in x for x in lines for names_m in [['FPV','POSE','L3'][m]])
  if i==2:assert len(lines)==1026 and sum('event=LOG_RECORDS_DROPPED ' in x and 'dropped=1 ' in x for x in lines)==1
  if i==3:assert text=='DO_NOT_OVERWRITE\n'
  if i==6:assert len(lines)==1 and '[truncated]' in text
  if i==7:assert 'file_offset=1234 io_counts_valid=1 expected_bytes=100 actual_bytes=17' in text and 'sps_valid=1 sps_version=3 sps_id=0 width=1920 height=1080' in text
  if i==10:
   assert len(lines)==101 and 'flush_calls=5' in p.stdout
   assert [int(x.split('event_seq=')[1].split()[0]) for x in lines]==list(range(1,102))
  if i==11:assert len(lines)==1 and 'flush_calls=1' in p.stdout
  if i==8:assert len(lines)==2 and 'level=WARN' in lines[0] and 'level=RECOVERED' in lines[1]
  results.append({'name':name,'rows':len(lines),'stderr':p.stderr,'stdout':p.stdout});print('PASS',name)
(W/'log-tests.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
