#!/usr/bin/env python3
"""Execute the production scratch-Data policy initializer with syscall stand-ins."""
import hashlib,json,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1];out=root/'build/cpu-desktop/watchdog-policy';out.mkdir(parents=True,exist_ok=True)
s=(root/'package/BootWatchdogPolicy.c').read_text();body=s[s.index('static const char policy'):]
prefix=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <errno.h>
#undef strlcat
#define strlcat k_strlcat
static size_t k_strlcat(char *d,const char *s,size_t n){size_t dl=strnlen(d,n),sl=strlen(s);if(dl==n)return n+sl;size_t c=sl<n-dl-1?sl:n-dl-1;memcpy(d+dl,s,c);d[dl+c]=0;return dl+sl;}
#include <fcntl.h>
#define open k_open
#define read k_read
#define write k_write
#define mkdir k_mkdir
#define fchown k_fchown
#define fchmod k_fchmod
#define fsync k_fsync
#define unlink k_unlink
#define printf(...) ((void)0)
#define stat64 stat
typedef void *proc_t;
struct mkdir_args {user_addr_t path;int mode;};
struct open_args {user_addr_t path;int flags,mode;};
struct read_args {int fd;user_addr_t cbuf;size_t nbyte;};
struct write_args {int fd;user_addr_t cbuf;size_t nbyte;};
struct fchown_args {int fd,uid,gid;};struct fchmod_args {int fd,mode;};
struct unlink_args {user_addr_t path;};struct fsync_args {int fd;};struct fstat64_args {int fd;user_addr_t ub;};struct close_args {int fd;};
static char jobs[200];static int enabled,calls,opens,closes,md_error,open_error,short_write,chown_error,bad_owner,close_error,marker_exists;
static unsigned char written_data[3072];static size_t written_size;
static unsigned char assistant_written[2][1024];static size_t assistant_written_size[2];static int assistant_exists[2],assistant_has_key[2],assistant_writes[2];
static const char assistant_dummy_without[]="bplist00\x00Dictation Enabled\x00";
static const char assistant_dummy_with[]="bplist00\x00Offline Dictation Status\x00";
static int read_pos[2];
static int setup_arg,reset_arg,lite_arg,unlink_error,unlinks;static char unlinked[2][128];
static int assistant_idx(const char *path){if(strstr(path,"/com.apple.assistant.support.plist"))return 0;if(strstr(path,"/com.apple.assistant.backedup.plist"))return 1;return -1;}
static int PE_parse_boot_argn(const char *key,void *out,int n){if(!strcmp(key,"sheng-lite")){assert(n==4);memcpy(out,&lite_arg,4);return lite_arg!=0;}if(!strcmp(key,"sheng-setup")){assert(n==4);memcpy(out,&setup_arg,4);return setup_arg!=0;}if(!strcmp(key,"sheng-data-reset")){assert(n==4);memcpy(out,&reset_arg,4);return reset_arg!=0;}if(!strcmp(key,"sheng-disable-jobs")){assert(n==200);memcpy(out,jobs,200);return jobs[0]!=0;}assert(!strcmp(key,"sheng-disable-watchdogd")&&n==4);memcpy(out,&enabled,4);return enabled!=0;}
static int copyout(const void *s,uintptr_t d,size_t n){++calls;memcpy((void *)d,s,n);return 0;}
static int copyin(uintptr_t s,void *d,size_t n){++calls;memcpy(d,(void *)s,n);return 0;}
static int k_unlink(proc_t p,struct unlink_args *a,int32_t *r){(void)p;(void)r;++calls;assert(unlinks<2);strcpy(unlinked[unlinks++],(char*)a->path);return unlink_error;}
static int k_mkdir(proc_t p,struct mkdir_args *a,int32_t *r){(void)p;(void)r;++calls;assert(!strcmp((char*)a->path,"/private/var/db/com.apple.xpc.launchd")&&a->mode==0755);return md_error;}
static int k_open(proc_t p,struct open_args *a,int32_t *r){(void)p;++calls;int ai=assistant_idx((char*)a->path);if(ai>=0){if(a->flags==(O_RDONLY|O_NOFOLLOW)){if(!assistant_exists[ai])return ENOENT;read_pos[ai]=0;*r=10+ai;return 0;}assert(a->flags==(O_WRONLY|O_CREAT|O_TRUNC|O_NOFOLLOW)&&a->mode==0600);assistant_written_size[ai]=0;assistant_writes[ai]++;*r=20+ai;return 0;}++opens;assert(a->mode==0644);if(strstr((char*)a->path,"disabled.migrated")){assert(a->flags==(O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW));if(marker_exists)return EEXIST;*r=8;return 0;}assert(a->flags==(O_WRONLY|O_CREAT|O_TRUNC|O_NOFOLLOW)&&strstr((char*)a->path,"/disabled.plist"));if(open_error)return open_error;*r=7;return 0;}
static int k_read(proc_t p,struct read_args *a,user_ssize_t *r){(void)p;++calls;int ai=a->fd-10;assert(ai==0||ai==1);const char *src=assistant_has_key[ai]?assistant_dummy_with:assistant_dummy_without;size_t slen=assistant_has_key[ai]?sizeof(assistant_dummy_with)-1:sizeof(assistant_dummy_without)-1;if((size_t)read_pos[ai]>=slen){*r=0;return 0;}size_t take=slen-(size_t)read_pos[ai];if(take>a->nbyte)take=a->nbyte;memcpy((void*)a->cbuf,src+read_pos[ai],take);read_pos[ai]+=(int)take;*r=(user_ssize_t)take;return 0;}
static int k_write(proc_t p,struct write_args *a,user_ssize_t *r){(void)p;++calls;if(a->fd==20||a->fd==21){int ai=a->fd-20;assert(a->nbyte<=0x1f0&&assistant_written_size[ai]+a->nbyte<sizeof(assistant_written[ai]));memcpy(assistant_written[ai]+assistant_written_size[ai],(void*)a->cbuf,a->nbyte);assistant_written_size[ai]+=a->nbyte;assistant_written[ai][assistant_written_size[ai]]=0;*r=(user_ssize_t)a->nbyte;return 0;}assert(a->fd==7&&a->nbyte<=0x1f0&&written_size+a->nbyte<sizeof(written_data));memcpy(written_data+written_size,(void*)a->cbuf,a->nbyte);written_size+=a->nbyte;written_data[written_size]=0;*r=(user_ssize_t)a->nbyte-short_write;return 0;}
static int k_fchown(proc_t p,struct fchown_args *a,int32_t *r){(void)p;(void)r;++calls;if(a->fd==20||a->fd==21){assert(a->uid==501&&a->gid==501);return 0;}assert(a->fd==7&&!a->uid&&!a->gid);return chown_error;}
static int k_fchmod(proc_t p,struct fchmod_args *a,int32_t *r){(void)p;(void)r;++calls;if(a->fd==20||a->fd==21){assert(a->mode==0600);return 0;}assert(a->fd==7&&a->mode==0644);return 0;}
static int k_fsync(proc_t p,struct fsync_args *a,int32_t *r){(void)p;(void)r;++calls;assert(a->fd==7||a->fd==20||a->fd==21);return 0;}
static int sys_fstat64(proc_t p,struct fstat64_args *a,int32_t *r){(void)p;(void)r;++calls;if(a->fd==20||a->fd==21){int ai=a->fd-20;struct stat st={.st_uid=501,.st_gid=501,.st_mode=0100600,.st_size=(off_t)assistant_written_size[ai]};memcpy((void*)a->ub,&st,sizeof(st));return 0;}assert(a->fd==7);struct stat st={.st_uid=bad_owner?502:0,.st_gid=0,.st_mode=0100644,.st_size=(off_t)written_size};memcpy((void*)a->ub,&st,sizeof(st));return 0;}
static int sys_close(proc_t p,struct close_args *a,int32_t *r){(void)p;(void)r;++calls;if(a->fd==10||a->fd==11||a->fd==20||a->fd==21)return 0;++closes;assert(a->fd==7||a->fd==8);return close_error;}
'''
main=r'''
static unsigned char scratch[4096];
static void reset(void){enabled=1;jobs[0]=0;calls=opens=closes=md_error=open_error=short_write=chown_error=bad_owner=close_error=marker_exists=0;written_size=0;setup_arg=reset_arg=lite_arg=unlink_error=unlinks=0;memset(assistant_exists,0,sizeof(assistant_exists));memset(assistant_has_key,0,sizeof(assistant_has_key));memset(assistant_writes,0,sizeof(assistant_writes));memset(assistant_written_size,0,sizeof(assistant_written_size));}
static int run(void){return sheng_boot_watchdog_policy(NULL,(uintptr_t)scratch);}
int main(void){
 reset();enabled=0;assert(!run()&&!calls);
 reset();enabled=0;strcpy(jobs,"com.apple.identityservicesd,com.apple.locationd");assert(!run()&&strstr((char*)written_data,"<key>com.apple.identityservicesd</key><true/><key>com.apple.locationd</key><true/>")&&!strstr((char*)written_data,"watchdogd"));
 reset();strcpy(jobs,"com.apple.locationd");assert(!run()&&strstr((char*)written_data,"watchdogd")&&strstr((char*)written_data,"com.apple.locationd"));
 reset();strcpy(jobs,"bad<label");assert(run()==EINVAL&&!opens);
 reset();memset(jobs,'a',199);assert(!run()&&written_size<sizeof(written_data));
 reset();memset(scratch+0x400,0x5a,0x400);assert(!run()&&!sheng_watchdog_policy_status&&opens==2&&closes==2&&written_size==strlen(policy)&&!memcmp(written_data,policy,written_size));
 for(unsigned i=0x400;i<0x800;++i)assert(scratch[i]==0x5a);
 reset();md_error=EEXIST;assert(!run()&&closes==2);
 reset();md_error=EACCES;assert(run()==EACCES&&!opens);
 reset();open_error=ELOOP;assert(run()==ELOOP&&!written_size&&!closes);   /* a symlink is refused */
 reset();short_write=1;assert(run()==EIO&&closes==1&&opens==1);
 reset();chown_error=EPERM;assert(run()==EPERM&&closes==1&&opens==1);
 reset();bad_owner=1;assert(run()==EINVAL&&closes==1&&opens==1);
 reset();close_error=EIO;assert(run()==EIO&&closes==1&&opens==1);
 reset();marker_exists=1;assert(!run()&&opens==2&&closes==1);
 /* sheng-lite=1 adds the built-in jobs, with or without other options. */
 reset();enabled=0;lite_arg=1;assert(!run()&&strstr((char*)written_data,"<key>com.apple.photoanalysisd</key><true/>")&&strstr((char*)written_data,"<key>com.apple.identityservicesd</key><true/>")&&!strstr((char*)written_data,"watchdogd")&&written_size<sizeof(written_data));
 reset();lite_arg=1;strcpy(jobs,"com.apple.locationd");assert(!run()&&strstr((char*)written_data,"watchdogd")&&strstr((char*)written_data,"com.apple.eyereliefd"));
 /* Compare the complete sch3 and sch4 policy bytes, including the default camera job. */
 reset();lite_arg=1;strcpy(jobs,"com.apple.cameracaptured");assert(!run());
 char baseline[sizeof(written_data)];memcpy(baseline,written_data,written_size);baseline[written_size]=0;
 reset();lite_arg=2;strcpy(jobs,"com.apple.cameracaptured");assert(!run());
 const char *extra="<key>com.apple.iconservices.iconservicesagent</key><true/>";
 char *key=strstr((char*)written_data,extra);assert(key);
 memmove(key,key+strlen(extra),strlen(key+strlen(extra))+1);
 assert(!strcmp(baseline,(char*)written_data) && !strstr(baseline,extra));
 reset();enabled=0;lite_arg=3;assert(!run()&&!opens);
 /* sheng-setup=1 removes Setup's completion flags (both files) before the policy, and works without any other option. */
 reset();enabled=0;setup_arg=1;assert(!run()&&unlinks==2&&!strcmp(unlinked[0],"/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist")&&!strcmp(unlinked[1],"/private/var/mobile/Library/Preferences/com.apple.purplebuddy.notbackedup.plist")&&!opens);
 reset();setup_arg=1;assert(!run()&&unlinks==2&&opens==2);
 reset();setup_arg=1;unlink_error=ENOENT;assert(!run()&&unlinks==2);   /* already absent is fine */
 reset();setup_arg=1;unlink_error=EACCES;assert(run()==EACCES&&unlinks==1&&!opens);
 reset();setup_arg=0;assert(!run()&&!unlinks);setup_arg=2;enabled=0;assert(!run()&&!unlinks);
 reset();enabled=0;reset_arg=2;assert(!run()&&unlinks==2);   /* erase Data and show Hello */
 reset();enabled=0;reset_arg=1;assert(!run()&&!unlinks);   /* erase Data, Setup stays skipped */
 /* Assistant Offline Dictation Status fix: writes when absent or missing key (even in binary bplist with NULs), skips when already present. */
 reset();assistant_exists[0]=1;assistant_has_key[0]=0;assistant_exists[1]=1;assistant_has_key[1]=1;assert(!run()&&!sheng_assistant_dictation_fix_status);
 assert(assistant_writes[0]==1&&strstr((char*)assistant_written[0],"<key>Offline Dictation Status</key><dict/>")&&strstr((char*)assistant_written[0],"<key>Dictation Enabled</key><false/>")&&strstr((char*)assistant_written[0],"<key>Dictation Allowed</key><true/>"));
 assert(assistant_writes[1]==0);
 reset();assistant_exists[0]=0;assistant_exists[1]=0;assert(!run()&&!sheng_assistant_dictation_fix_status&&assistant_writes[0]==1&&assistant_writes[1]==1);
 assert(strstr((char*)assistant_written[1],"<key>Offline Dictation Status</key><dict/>")&&strstr((char*)assistant_written[1],"<key>Always Print Siri Response Override</key><false/>"));
 return 0;
}
'''
(out/'test.c').write_text(prefix+body+main)
subprocess.run(['clang','-std=c11','-Wall','-Wextra','-Werror','-O1','-g','-fsanitize=address,undefined',str(out/'test.c'),'-o',str(out/'test')],check=True,timeout=45)
subprocess.run([str(out/'test')],check=True,timeout=10)
(out/'report.json').write_text(json.dumps(dict(passed=True,source_body_sha256=hashlib.sha256(body.encode()).hexdigest(),syscalls_substituted=True,hardware_policy_accepted=False),indent=2)+'\n')
print('PASS: production policy initializer; opt-in gate, exact content, ownership/mode checks, no overwrite, partial-write/close failures, marker and cleanup')
