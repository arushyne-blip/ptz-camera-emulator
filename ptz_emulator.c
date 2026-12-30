/* Copyright (C) 2026 t.mizukami
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Panasonic-style PTZ camera emulator (clean-room, protocol-behaviour
 * only).  Implements the publicly documented HTTP CGI command style
 * (aw_ptz / aw_cam) well enough to develop control software without
 * hardware.  Not affiliated with Panasonic; see NOTICE.
 *
 * C11, libc + pthreads only.  Video is deliberately not encoded here:
 * still test images are switched/crop-scaled, and a short MP4 made
 * with ffmpeg can be served as-is (--video).
 */
#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  define _CRT_SECURE_NO_WARNINGS
#  define _USE_MATH_DEFINES
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  include <windows.h>
#  include <process.h>
#else
#  define _POSIX_C_SOURCE 200809L
#  define _DEFAULT_SOURCE
#  include <arpa/inet.h>
#  include <dirent.h>
#  include <netinet/in.h>
#  include <pthread.h>
#  include <sys/socket.h>
#  include <sys/wait.h>
#  include <unistd.h>
#endif
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#ifndef M_PI
#  define M_PI 3.14159265358979323846
#endif

/* ---- portability layer: POSIX and Windows (MSVC, C++17) ---- */
#if defined(_WIN32)
typedef SOCKET socket_t;
typedef int socklen_t;
typedef ptrdiff_t ssize_t;
typedef long ptz_pid_t;
#  define PTZ_INVALID_SOCKET INVALID_SOCKET
#  define PTZ_MSG_NOSIGNAL 0
#  define strdup _strdup
static int close_socket(socket_t fd){ return closesocket(fd); }
static void sleep_ms(int ms){ Sleep((DWORD)ms); }
typedef SRWLOCK pthread_mutex_t;
#  define PTHREAD_MUTEX_INITIALIZER SRWLOCK_INIT
static int pthread_mutex_init(pthread_mutex_t *m, const void *a){
    (void)a; InitializeSRWLock(m); return 0; }
static int pthread_mutex_lock(pthread_mutex_t *m){
    AcquireSRWLockExclusive(m); return 0; }
static int pthread_mutex_unlock(pthread_mutex_t *m){
    ReleaseSRWLockExclusive(m); return 0; }
typedef HANDLE pthread_t;
struct ptz_thread_arg { void *(*fn)(void*); void *arg; };
static unsigned __stdcall ptz_thread_main(void *p){
    struct ptz_thread_arg *a=(struct ptz_thread_arg*)p;
    void *(*fn)(void*)=a->fn; void *arg=a->arg; free(a);
    fn(arg); return 0; }
static int pthread_create(pthread_t *t, const void *attr,
                          void *(*fn)(void*), void *arg){
    (void)attr;
    struct ptz_thread_arg *a=(struct ptz_thread_arg*)malloc(sizeof *a);
    if(!a) return -1;
    a->fn=fn; a->arg=arg;
    uintptr_t h=_beginthreadex(NULL,0,ptz_thread_main,a,0,NULL);
    if(!h){ free(a); return -1; }
    *t=(HANDLE)h; return 0; }
static int pthread_detach(pthread_t t){ CloseHandle(t); return 0; }
static int ptz_rename(const char *from, const char *to){
    return MoveFileExA(from,to,MOVEFILE_REPLACE_EXISTING)?0:-1; }
#else
typedef int socket_t;
typedef pid_t ptz_pid_t;
#  define PTZ_INVALID_SOCKET (-1)
#  define PTZ_MSG_NOSIGNAL MSG_NOSIGNAL
static int close_socket(socket_t fd){ return close(fd); }
static void sleep_ms(int ms){
    struct timespec ts={ms/1000,(long)(ms%1000)*1000000L};
    nanosleep(&ts,NULL); }
static int ptz_rename(const char *from, const char *to){
    return rename(from,to); }
#endif

static double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static double now_s(void) {
#if defined(_WIN32)
    static LARGE_INTEGER freq; LARGE_INTEGER t;
    if(!freq.QuadPart) QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t);
    return (double)t.QuadPart/(double)freq.QuadPart;
#else
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
#endif
}

/* ---------------- models ---------------- */
/* Per-model capabilities. Values from public spec sheets, approximate
 * approximate. family: 0=AW (aw_ptz/aw_cam),
 * 1=i-PRO (camctrl CGI). drive: 0=direct, 1=gear. */
typedef struct {
    const char *name; int family;
    double pan_max, tilt_lo, tilt_hi, zoom_x, max_speed;
    int presets, drive, ndi, sdi, tracking;
    double mass_kg, inertia_kgm2, torque_nm, com_m; /* physics estimates */
} Model;
static const Model MODELS[] = {
 /* name        fam pan  tlo thi zoom spd pre drv ndi sdi trk */
 {"AW-UE160",   0, 175, -30,210, 20, 180,100, 1, 1, 1, 1,4.6,0.055,2.6,0.055},
 {"AW-UE100",   0, 175, -30,210, 24, 180,100, 0, 1, 1, 1,4.1,0.046,2.2,0.050},
 {"AW-UE80",    0, 175, -30, 90, 24, 180,100, 0, 1, 1, 1,2.0,0.020,1.2,0.040},
 {"AW-UE50",    0, 175, -30, 90, 24, 180,100, 0, 1, 1, 0,1.7,0.016,1.0,0.038},
 {"AW-UE40",    0, 175, -30, 90, 24, 180,100, 0, 1, 0, 0,1.5,0.014,0.9,0.036},
 {"AW-UE30",    0, 175, -30, 90, 20, 180,100, 0, 1, 1, 0,1.5,0.014,0.9,0.036},
 {"AW-UE20",    0, 170, -30, 90, 12,  90,100, 1, 0, 0, 0,1.0,0.009,0.55,0.030},
 {"AW-HE130",   0, 175, -30,210, 20,  90,100, 1, 0, 1, 0,3.0,0.034,1.6,0.045},
 {"AW-HE40",    0, 175, -30, 90, 30,  90,100, 1, 0, 1, 0,1.5,0.014,0.8,0.036},
 {"WV-X6531",   1, 180, -15,195, 40, 450,256, 1, 0, 0, 1,5.5,0.070,3.0,0.060},
 {"WV-S65340",  1, 180, -15,195, 40, 450,256, 1, 0, 0, 1,5.8,0.075,3.2,0.062},
 {"WV-X6511",   1, 180, -15,195, 30, 300,256, 1, 0, 0, 0,4.8,0.058,2.6,0.055},
};
static const Model *find_model(const char *n) {
    for (size_t i=0;i<sizeof MODELS/sizeof *MODELS;i++)
        if (!strcmp(MODELS[i].name,n)) return &MODELS[i];
    return NULL;
}
static void enc16(char *out, double v, double lo, double hi) {
    sprintf(out,"%04X",(unsigned)lround(clampd((v-lo)/(hi-lo),0,1)*65535.0));
}
static double dec16(const char *s, double lo, double hi) {
    char buf[5]; memcpy(buf,s,4); buf[4]=0;
    return lo + (strtol(buf,NULL,16)/65535.0)*(hi-lo);
}

/* ---------------- test still images (PPM P6) ---------------- */
typedef struct { char name[128]; int w,h; uint8_t *rgb; } Image;
#define MAX_IMAGES 64
static Image g_images[MAX_IMAGES];
static int g_nimages = 0;

static int load_ppm(const char *path, Image *im) {
    FILE *f=fopen(path,"rb");
    if(!f){ fprintf(stderr,"load_ppm %s: %s\n",path,strerror(errno));
            return -1; }
    char magic[3]={0}; int maxv=0;
    if (fscanf(f,"%2s",magic)!=1 || strcmp(magic,"P6")) { fclose(f); return -1; }
    int vals[3], got=0;
    while (got<3) { int c=fgetc(f);
        if (c=='#') { while(c!='\n'&&c!=EOF) c=fgetc(f); }
        else if (c!=EOF && isspace(c)) continue;
        else { ungetc(c,f); if(fscanf(f,"%d",&vals[got])!=1){fclose(f);return -1;} got++; }
    }
    im->w=vals[0]; im->h=vals[1]; maxv=vals[2];
    if (im->w<=0||im->h<=0||im->w>8192||im->h>8192||maxv!=255){fclose(f);return -1;}
    fgetc(f); /* single whitespace after maxval */
    size_t n=(size_t)im->w*im->h*3;
    im->rgb=(uint8_t*)malloc(n);
    if (!im->rgb || fread(im->rgb,1,n,f)!=n){
        fprintf(stderr,"load_ppm %s: %s\n",path,
                im->rgb?"short read":"out of memory");
        free(im->rgb); im->rgb=NULL; fclose(f); return -1; }
    fclose(f); return 0;
}
static int cmp_str(const void*a,const void*b){return strcmp(*(char*const*)a,*(char*const*)b);}
static void load_images(const char *dir) {
    char *names[MAX_IMAGES*4]; int nn=0;
#if defined(_WIN32)
    char pattern[1024];
    snprintf(pattern,sizeof pattern,"%s\\*.ppm",dir);
    WIN32_FIND_DATAA fd; HANDLE h=FindFirstFileA(pattern,&fd);
    if(h==INVALID_HANDLE_VALUE){
        fprintf(stderr,"testimages dir %s: not found\n",dir); return; }
    do {
        if(!(fd.dwFileAttributes&FILE_ATTRIBUTE_DIRECTORY)
           && nn<(int)(sizeof names/sizeof *names)){
            names[nn]=strdup(fd.cFileName);
            if(names[nn]) nn++;
            else fprintf(stderr,"load_images: out of memory\n");
        }
    } while(FindNextFileA(h,&fd));
    FindClose(h);
#else
    DIR *d=opendir(dir);
    if(!d){fprintf(stderr,"testimages dir %s: %s\n",dir,strerror(errno));return;}
    struct dirent *e;
    while((e=readdir(d)) && nn<(int)(sizeof names/sizeof *names)) {
        size_t L=strlen(e->d_name);
        if (L>4 && !strcmp(e->d_name+L-4,".ppm")
            && nn<(int)(sizeof names/sizeof *names)){
            names[nn]=strdup(e->d_name);
            if(names[nn]) nn++;
            else fprintf(stderr,"load_images: out of memory\n");
        }
    }
    closedir(d);
#endif
    qsort(names,(size_t)nn,sizeof *names,cmp_str);
    /* Every names[] entry is freed exactly once at cleanup below,
     * including entries past MAX_IMAGES and after a load failure. */
    for(int i=0;i<nn && g_nimages<MAX_IMAGES;i++){
        char path[1024];
#if defined(_WIN32)
        snprintf(path,sizeof path,"%s\\%s",dir,names[i]);
#else
        snprintf(path,sizeof path,"%s/%s",dir,names[i]);
#endif
        Image *im=&g_images[g_nimages];
        snprintf(im->name,sizeof im->name,"%s",names[i]);
        char *dot=strrchr(im->name,'.'); if(dot)*dot=0;
        if(load_ppm(path,im)==0) g_nimages++;
    }
    for(int i=0;i<nn;i++){ free(names[i]); names[i]=NULL; }
}
static void make_fallback_image(void){
    if(g_nimages) return;
    Image *im=&g_images[0]; strcpy(im->name,"builtin-grid");
    im->w=1280; im->h=720; im->rgb=(uint8_t*)malloc((size_t)im->w*(size_t)im->h*3);
    if(!im->rgb){ fprintf(stderr,"make_fallback_image: out of memory\n");
                  im->w=im->h=0; return; }
    for(int y=0;y<im->h;y++)for(int x=0;x<im->w;x++){
        uint8_t *p=im->rgb+((size_t)y*im->w+x)*3;
        int gx=x/80, gy=y/80;
        p[0]=(gx+gy)%2?200:40; p[1]=(gx+gy)%2?60:60; p[2]=(gx+gy)%2?60:120;
        if(x%80==0||y%80==0){p[0]=p[1]=p[2]=255;}
    }
    g_nimages=1;
}

/* ---------------- camera state ---------------- */
typedef struct { bool used; double pan,tilt,zoom,focus,iris; char image[128]; } Preset;
typedef struct {
    pthread_mutex_t lock;
    const Model *model;
    double preset_speed, manual_speed, accel, jerk, settle_deg, settle_time;
    double pan, tilt, zoom, focus, iris;
    double vel[4];            /* pan,tilt,zoom,focus goals /s */
    double act_vel[2], act_accel[2], lens_vel[2];
    bool traj; double tr_t,tr_dur,p0,t0,tp,tt,z0,tz; bool tr_has_z; double tr_dist;
    bool settle; double st_t, st_pan, st_tilt, st_dx, st_dy;
    bool power; int tally, scene, last_preset;
    int af, wb, shutter, gain, brightness, detail, pedestal, colortemp;
    int tracking_on, auto_iris, nd_filter, gamma, preset_speed_idx;
    int tally_enable, freeze_preset, preset_scope;
    double frozen_pan, frozen_tilt, frozen_zoom; bool frozen;
    char title[64], stream_mode[32];
    /* generic OSx:xx setting store (OSJ/OSI/OSE/OSA/OSD/OSG) */
    struct { char code[8]; int value; } osx[128]; int n_osx;
    struct { char key[64]; char value[128]; } kv[64]; int n_kv; /* last_preset -1 none */
    Preset presets[100];
    int image_idx;
    char *config, *video_path;
    char *rtsp_publish, *rtsp_source, *ffmpeg_path; ptz_pid_t ffmpeg_pid;
    char *auth; /* user:pass for admin CGI, NULL=off */
    /* physical emulation (estimates, see README) */
    char mount[24], carrier[24];
    double mount_pitch, mount_roll, gravity_scale;
    double carrier_accel[3], sine_amp, sine_freq, vibration;
    double phys_off[2], phys_off_vel[2], droop_deg[2];
    double grav_torque_nm, disturb_torque_nm[2], current_a;
    double backlash_deg, friction, phys_t;
    double phys_stiff;   /* Nm/deg override, 0 = per-model default */
    double phys_damping; /* servo damping ratio zeta, default 0.55 */
    /* carrier depart/stop cycle */
    double carrier_speed_min, carrier_speed_max; /* km/h */
    double carrier_interval, carrier_interval_min, carrier_interval_max;
    double carrier_move_prob, carrier_accel_rate;
    double carrier_speed, carrier_target_speed, carrier_timer;
    double carrier_next_in, carrier_long_accel;
    int carrier_moving, carrier_cycle; uint32_t rng_state;
} Camera;
/* Locking discipline for g_cam: every mutable field is read and
 * written only while holding g_cam.lock (motion thread, command
 * handlers, /state, /physics).  The exceptions are fields set once
 * in main() before any thread starts and never changed afterwards --
 * model (points into the const MODELS table), config, video_path,
 * rtsp_*, ffmpeg_path, auth -- which may be read without the lock.
 * save_presets() assumes the caller already holds the lock. */
static Camera g_cam;

static void save_presets(void){ /* caller holds lock */
    if(!g_cam.config) return;
    char tmp[1024]; snprintf(tmp,sizeof tmp,"%s.tmp",g_cam.config);
    FILE *f=fopen(tmp,"w");
    if(!f){ fprintf(stderr,"save_presets %s: %s\n",tmp,strerror(errno));
            return; }
    fprintf(f,"{\"model\": \"%s\", \"presets\": {",g_cam.model->name);
    bool first=true;
    for(int i=0;i<100;i++) if(g_cam.presets[i].used){
        Preset *p=&g_cam.presets[i];
        fprintf(f,"%s\"%d\": {\"pan\": %.4f, \"tilt\": %.4f, \"zoom\": %.4f, "
                  "\"focus\": %.4f, \"iris\": %.4f, \"image\": \"%s\"}",
                first?"":", ",i,p->pan,p->tilt,p->zoom,p->focus,p->iris,p->image);
        first=false;
    }
    fprintf(f,"}}\n"); fclose(f);
    if(ptz_rename(tmp,g_cam.config)!=0)
        fprintf(stderr,"save_presets rename %s -> %s: %s\n",
                tmp,g_cam.config,strerror(errno));
}
/* Minimal preset JSON reader: scans "N": { ... } blocks written by us
 * (and by the Python reference, minus image).
 * Limits, by design (stdlib only, no JSON library): no string escapes
 * or \u sequences, no nested objects/arrays inside a preset, keys must
 * be plain numbers 0..99, values plain numbers, and the image name
 * must not contain a quote.  Anything else is ignored, not repaired;
 * hand-edited files should keep the shape save_presets() writes. */
static void load_presets(void){
    if(!g_cam.config) return;
    FILE *f=fopen(g_cam.config,"rb");
    if(!f){ if(errno!=ENOENT) /* missing file = first run, not an error */
                fprintf(stderr,"load_presets %s: %s\n",
                        g_cam.config,strerror(errno));
            return; }
    fseek(f,0,SEEK_END); long n=ftell(f); fseek(f,0,SEEK_SET);
    if(n<=0||n>1<<20){
        if(n>1<<20) fprintf(stderr,"load_presets %s: file too large\n",
                            g_cam.config);
        fclose(f); return; }
    char *buf=(char*)malloc((size_t)n+1);
    if(!buf){ fprintf(stderr,"load_presets: out of memory\n");
              fclose(f); return; }
    if(fread(buf,1,(size_t)n,f)!=(size_t)n){
        fprintf(stderr,"load_presets %s: short read\n",g_cam.config);
        free(buf); fclose(f); return; }
    buf[n]=0; fclose(f);
    char *p=strstr(buf,"\"presets\""); if(!p){free(buf);return;}
    while((p=strchr(p,'"'))){
        char *end; long idx=strtol(p+1,&end,10);
        if(end==p+1||*end!='"'||idx<0||idx>99){p++;continue;}
        char *brace=strchr(end,'{'); if(!brace) break;
        char *close=strchr(brace,'}'); if(!close) break;
        Preset *pr=&g_cam.presets[idx]; memset(pr,0,sizeof *pr); pr->used=true;
        pr->focus=pr->iris=0.5;
        struct {const char*k; double*v;} fields[]={
            {"\"pan\"",&pr->pan},{"\"tilt\"",&pr->tilt},{"\"zoom\"",&pr->zoom},
            {"\"focus\"",&pr->focus},{"\"iris\"",&pr->iris}};
        for(size_t i=0;i<sizeof fields/sizeof *fields;i++){
            char *q=strstr(brace,fields[i].k);
            if(q&&q<close){ q=strchr(q,':'); if(q) *fields[i].v=strtod(q+1,NULL); }
        }
        char *q=strstr(brace,"\"image\"");
        if(q&&q<close){ q=strchr(q,':'); if(q){ q=strchr(q,'"');
            if(q){ char *e2=strchr(q+1,'"');
                if(e2&&(size_t)(e2-q-1)<sizeof pr->image){
                    memcpy(pr->image,q+1,e2-q-1); pr->image[e2-q-1]=0; } } } }
        p=close+1;
    }
    free(buf);
}
static int image_index_by_name(const char *name){
    for(int i=0;i<g_nimages;i++) if(!strcmp(g_images[i].name,name)) return i;
    return -1;
}

static void notify_event(const char *msg);
/* ---- physical emulation: mounting, gravity, moving carrier ----
 * Estimates only: COM offset and torque limits are representative,
 * not measured from hardware. Gravity torque on the tilt axis makes
 * lifting slower than lowering (sign flips for ceiling mount);
 * carrier acceleration adds disturbance torque, seen as droop/lag
 * through a second-order servo response. */
static double mount_sign(const Camera *c){
    if(!strcmp(c->mount,"ceiling")) return -1.0;
    if(!strncmp(c->mount,"wall",4)) return 0.25;
    return 1.0;
}
static double gravity_torque(const Camera *c){
    double tilt_r=(c->tilt+c->mount_pitch)*M_PI/180.0;
    return c->model->mass_kg*9.81*c->gravity_scale*c->model->com_m
           *cos(tilt_r)*mount_sign(c);
}
static double actual_pan(const Camera *c){ return c->pan+c->phys_off[0]; }
static double actual_tilt(const Camera *c){ return c->tilt+c->phys_off[1]; }
static double rng_unit(Camera *c){ /* xorshift32, seeded, reproducible */
    uint32_t x=c->rng_state?c->rng_state:2463534242u;
    x^=x<<13; x^=x>>17; x^=x<<5; c->rng_state=x;
    return (x>>8)/16777216.0;
}
static void carrier_decide(Camera *c){
    c->carrier_cycle++;
    double lo=c->carrier_interval_min>0?c->carrier_interval_min:c->carrier_interval;
    double hi=c->carrier_interval_max>0?c->carrier_interval_max:c->carrier_interval;
    if(hi<lo)hi=lo;
    c->carrier_next_in=lo+rng_unit(c)*(hi-lo);
    c->carrier_timer=0;
    if(!strcmp(c->carrier,"static")||rng_unit(c)>=c->carrier_move_prob){
        c->carrier_moving=0; c->carrier_target_speed=0;
    } else {
        c->carrier_moving=1;
        double slo=c->carrier_speed_min, shi=c->carrier_speed_max;
        if(shi<slo)shi=slo;
        c->carrier_target_speed=slo+rng_unit(c)*(shi-slo);
    }
}
static void physics_update(Camera *c,double dt){
    c->phys_t+=dt;
    /* depart/stop cycle: periodically decide move or stay */
    if(strcmp(c->carrier,"static")){
        c->carrier_timer+=dt;
        if(c->carrier_next_in<=0||c->carrier_timer>=c->carrier_next_in)
            carrier_decide(c);
    } else { c->carrier_moving=0; c->carrier_target_speed=0; }
    double tgt_ms=c->carrier_target_speed/3.6;
    double cur_ms=c->carrier_speed/3.6;
    double rate=(tgt_ms>cur_ms?c->carrier_accel_rate
                              :c->carrier_accel_rate*1.5);
    double dv=clampd(tgt_ms-cur_ms,-rate*dt,rate*dt);
    c->carrier_long_accel=dt>0?dv/dt:0;
    c->carrier_speed=(cur_ms+dv)*3.6;
    double move_factor=c->carrier_speed>0.5?1.0:0.0;
    double ax=c->carrier_accel[0]+c->carrier_long_accel,
           ay=c->carrier_accel[1], az=c->carrier_accel[2];
    if(c->sine_amp>0&&(move_factor>0||strcmp(c->carrier,"vehicle"))){
        double ph=2*M_PI*c->sine_freq*c->phys_t;
        if(!strcmp(c->carrier,"ship")){ ay+=c->sine_amp*sin(ph); az+=0.4*c->sine_amp*sin(ph+1.1); }
        else if(!strcmp(c->carrier,"drone")){ ax+=c->sine_amp*sin(ph); ay+=0.7*c->sine_amp*cos(ph*0.83); az+=0.5*c->sine_amp*sin(ph*1.7); }
        else { ax+=c->sine_amp*sin(ph); }
    }
    double pan_r=c->pan*M_PI/180.0;
    double fwd=ax*cos(pan_r)+ay*sin(pan_r);
    double side=-ax*sin(pan_r)+ay*cos(pan_r);
    double m=c->model->mass_kg, r=c->model->com_m;
    c->grav_torque_nm=gravity_torque(c);
    c->disturb_torque_nm[1]=c->grav_torque_nm + m*r*(fwd+az*0.5)*mount_sign(c);
    c->disturb_torque_nm[0]=m*r*side + m*9.81*r*sin(c->mount_roll*M_PI/180.0);
    /* Nm per deg; --stiff overrides the per-model default. */
    double stiff=c->phys_stiff>0? c->phys_stiff
                 : (c->power? (c->model->drive?1.8:3.5) : 1.5);
    double vib=c->vibration*move_factor*sin(2*M_PI*13.0*c->phys_t);
    double target[2]={clampd(c->disturb_torque_nm[0]/stiff,-3,3)+vib*0.3,
                      clampd(-c->disturb_torque_nm[1]/stiff,-3,3)+vib};
    double wn=c->model->drive?7.0:11.0;
    double zeta=c->phys_damping>0? c->phys_damping : 0.55; /* --damping */
    for(int i=0;i<2;i++){
        double acc=(target[i]-c->phys_off[i])*wn*wn
                   -2*zeta*wn*c->phys_off_vel[i];
        c->phys_off_vel[i]+=acc*dt;
        c->phys_off[i]+=c->phys_off_vel[i]*dt;
        c->droop_deg[i]=target[i];
    }
    double load=fabs(c->disturb_torque_nm[1])/fmax(0.1,c->model->torque_nm);
    double dyn=c->model->inertia_kgm2*
        (fabs(c->act_accel[0])+fabs(c->act_accel[1]))*M_PI/180.0
        /fmax(0.1,c->model->torque_nm);
    c->current_a=0.35+1.6*fmin(1.5,load)+0.8*fmin(1.0,dyn)
                 +(c->traj?0.25:0.0);
}
/* ---------------- motion: direct-drive S-curve ---------------- */
static void begin_settle(double tp,double tt,double dx,double dy){
    Camera *c=&g_cam;
    if(c->settle_time>0&&c->settle_deg>0){
        c->settle=true;c->st_t=0;c->st_pan=tp;c->st_tilt=tt;c->st_dx=dx;c->st_dy=dy;
    } else { c->settle=false; c->pan=tp; c->tilt=tt; }
    c->act_vel[0]=c->act_vel[1]=c->act_accel[0]=c->act_accel[1]=0;
}
static void start_target(double tp,double tt,bool has_z,double tz,double speed){
    Camera *c=&g_cam;
    double dp=tp-c->pan, dt=tt-c->tilt, dist=hypot(dp,dt);
    if(dist<1e-9){ c->traj=false; if(has_z)c->zoom=tz; begin_settle(tp,tt,1,0); return; }
    double vmax=fmax(0.08,speed);
    /* gravity: lifting against torque is slower, lowering faster;
     * ceiling mount flips the sign via mount_sign(). */
    double load=clampd(fabs(gravity_torque(c))/fmax(0.1,c->model->torque_nm),0,1);
    double opposing=mount_sign(c)*cos((c->tilt+tt)/2*M_PI/180.0)
                    *(dt>0?1:(dt<0?-1:0));
    double grav_factor=1.0 + (opposing>0?0.45*load*opposing
                                        :0.22*load*opposing);
    double fric_factor=1.0 + (c->model->drive?0.15:0.03);
    double dur=fmax(fmax(1.875*dist/vmax,
                         sqrt(5.7735*dist/fmax(1.0,c->accel))),
                    fmax(cbrt(60.0*dist/fmax(1.0,c->jerk)),0.15))
              *grav_factor*fric_factor;
    c->traj=true;c->tr_t=0;c->tr_dur=dur;c->p0=c->pan;c->t0=c->tilt;
    c->tp=tp;c->tt=tt;c->z0=c->zoom;c->tz=tz;c->tr_has_z=has_z;c->tr_dist=dist;
    c->settle=false;
}
static void ramp(double *cur,double *accel,double goal,double dt,double amax,double jmax){
    double err=goal-*cur;
    double want=clampd(err/fmax(dt,1e-3),-amax,amax);
    if(fabs(err)<=(*accel)*(*accel)/(2.0*jmax)+1e-9) want=0;
    *accel+=clampd(want-*accel,-jmax*dt,jmax*dt);
    *cur+=*accel*dt;
    if((goal-*cur)*err<=0 && fabs(goal-*cur)<fabs(*accel)*dt){*cur=goal;*accel=0;}
}
static void *motion_thread(void *arg){
    (void)arg; Camera *c=&g_cam; double last=now_s();
    for(;;){
        sleep_ms(10);
        double now=now_s(), dt=fmin(0.05,now-last); last=now;
        pthread_mutex_lock(&c->lock);
        physics_update(c,dt);
        if(c->power){
            if(c->traj){
                c->tr_t+=dt;
                double u=clampd(c->tr_t/c->tr_dur,0,1);
                double s=10*u*u*u-15*u*u*u*u+6*u*u*u*u*u;
                double ds=(30*u*u-60*u*u*u+30*u*u*u*u)/c->tr_dur;
                c->pan=c->p0+(c->tp-c->p0)*s;
                c->tilt=c->t0+(c->tt-c->t0)*s;
                if(c->tr_has_z) c->zoom=c->z0+(c->tz-c->z0)*s;
                c->act_vel[0]=(c->tp-c->p0)*ds; c->act_vel[1]=(c->tt-c->t0)*ds;
                if(u>=1.0){
                    double tp=c->tp,tt=c->tt;
                    double dx=(tp-c->p0)/c->tr_dist, dy=(tt-c->t0)/c->tr_dist;
                    if(c->tr_has_z)c->zoom=c->tz;
                    c->traj=false; c->frozen=false; begin_settle(tp,tt,dx,dy);
                    if(c->last_preset>=0){ char m[16];
                        snprintf(m,sizeof m,"q%02d",c->last_preset);
                        notify_event(m); }
                }
            } else if(c->settle){
                c->st_t+=dt;
                double decay=exp(-4.0*c->st_t/c->settle_time);
                double off=c->settle_deg*decay*sin(2*M_PI*c->st_t/0.12);
                c->pan=c->st_pan+c->st_dx*off; c->tilt=c->st_tilt+c->st_dy*off;
                if(c->st_t>=c->settle_time){c->pan=c->st_pan;c->tilt=c->st_tilt;c->settle=false;}
            } else {
                double fric=c->model->drive?0.82:0.97;
                double lift=clampd(1.0-0.35*fabs(c->grav_torque_nm)
                    /fmax(0.1,c->model->torque_nm),0.4,1.0);
                for(int i=0;i<2;i++){
                    double am=c->accel*fric*(i==1?lift:1.0);
                    ramp(&c->act_vel[i],&c->act_accel[i],c->vel[i],dt,am,c->jerk);
                }
                c->pan+=c->act_vel[0]*dt; c->tilt+=c->act_vel[1]*dt;
                double dummy=0;
                ramp(&c->lens_vel[0],&dummy,c->vel[2],dt,2.0,20.0);
                dummy=0; ramp(&c->lens_vel[1],&dummy,c->vel[3],dt,2.0,20.0);
                c->zoom+=c->lens_vel[0]*dt; c->focus+=c->lens_vel[1]*dt;
            }
            if(c->pan<=-c->model->pan_max||c->pan>=c->model->pan_max)c->act_vel[0]=0;
            if(c->tilt<=c->model->tilt_lo||c->tilt>=c->model->tilt_hi)c->act_vel[1]=0;
            c->pan=clampd(c->pan,-c->model->pan_max,c->model->pan_max);
            c->tilt=clampd(c->tilt,c->model->tilt_lo,c->model->tilt_hi);
            c->zoom=clampd(c->zoom,0,1); c->focus=clampd(c->focus,0,1);
        }
        pthread_mutex_unlock(&c->lock);
    }
    return NULL;
}


/* Update notification: /cgi-bin/event?connect=start&my_port=N&uid=0
 * Camera connects back to the terminal port and pushes changed
 * values (qnn preset complete, OSF:2, qSV...). LAN only. */
static socket_t g_event_fd=PTZ_INVALID_SOCKET; static pthread_mutex_t g_event_lock=PTHREAD_MUTEX_INITIALIZER;
static void notify_event(const char *msg){
    pthread_mutex_lock(&g_event_lock);
    if(g_event_fd!=PTZ_INVALID_SOCKET){
        char line[256]; int n=snprintf(line,sizeof line,"%s\r\n",msg);
        if(send(g_event_fd,line,n,PTZ_MSG_NOSIGNAL)<=0){
            close_socket(g_event_fd); g_event_fd=PTZ_INVALID_SOCKET; }
    }
    pthread_mutex_unlock(&g_event_lock);
}
static void *event_version_thread(void *a){ (void)a;
    for(;;){ sleep_ms(60000);
        char m[128]; snprintf(m,sizeof m,"qSV:emulator-2.0-c-%s",g_cam.model->name);
        notify_event(m); }
    return NULL;
}
/* ---------------- commands (mirror Python reference) ---------------- */
static double speed_of(const char *nn){ /* 01..99, 50=stop */
    return (atoi(nn)-50)/49.0*g_cam.manual_speed;
}
static void aw_ptz(const char *cmd,char *out,size_t outn){
    Camera *c=&g_cam; size_t L=strlen(cmd);
    pthread_mutex_lock(&c->lock);
    if(!c->power && strncmp(cmd,"#O",2)){snprintf(out,outn,"eR2:%.2s",cmd+1);goto done;}
    if(!strncmp(cmd,"#PTS",4)&&L==8){
        c->traj=false;c->settle=false;
        char a[3]={cmd[4],cmd[5],0},b[3]={cmd[6],cmd[7],0};
        c->vel[0]=speed_of(a); c->vel[1]=speed_of(b);
        snprintf(out,outn,"pTS%s",cmd+4);
    } else if(!strncmp(cmd,"#Z",2)&&L==4){
        c->vel[2]=(atoi(cmd+2)-50)/49.0*0.25; snprintf(out,outn,"z%s",cmd+2);
    } else if(!strncmp(cmd,"#F",2)&&L==4){
        c->vel[3]=(atoi(cmd+2)-50)/49.0*0.25; snprintf(out,outn,"f%s",cmd+2);
    } else if((!strncmp(cmd,"#AXZ",4)||!strncmp(cmd,"#AXF",4)||!strncmp(cmd,"#AXI",4))&&L==7){
        double v=clampd(strtol(cmd+4,NULL,16)/4095.0,0,1);
        if(cmd[3]=='Z'){c->zoom=v;c->vel[2]=0;}
        if(cmd[3]=='F'){c->focus=v;c->vel[3]=0;}
        if(cmd[3]=='I')c->iris=v;
        snprintf(out,outn,"ax%c%s",tolower(cmd[3]),cmd+4);
        for(char*p=out;*p;p++) if(p>out+2)*p=toupper(*p);
    } else if(!strcmp(cmd,"#GZ")) snprintf(out,outn,"gz%03X",(unsigned)lround(c->zoom*4095));
    else if(!strcmp(cmd,"#GF")) snprintf(out,outn,"gf%03X",(unsigned)lround(c->focus*4095));
    else if(!strcmp(cmd,"#GI")) snprintf(out,outn,"gi%03X",(unsigned)lround(c->iris*4095));
    else if(!strcmp(cmd,"#LPI")) snprintf(out,outn,"lpi%03X%03X%03X",
        (unsigned)lround(c->zoom*4095),(unsigned)lround(c->focus*4095),
        (unsigned)lround(c->iris*4095));
    else if(!strncmp(cmd,"#APC",4)&&L>=12){
        double tp=dec16(cmd+4,-c->model->pan_max,c->model->pan_max);
        double tt=dec16(cmd+8,c->model->tilt_lo,c->model->tilt_hi);
        double speed=c->preset_speed;
        if(L>=14) speed=fmax(1.0,atoi(cmd+12)/99.0*180.0);
        c->vel[0]=c->vel[1]=0;
        start_target(tp,tt,false,0,speed);
        snprintf(out,outn,"aPC%.8s",cmd+4);
        for(char*p=out+3;*p;p++)*p=toupper(*p);
    } else if(!strcmp(cmd,"#PTV")||!strcmp(cmd,"#PTD")){
        char a[8],b[8];
        enc16(a,actual_pan(c),-c->model->pan_max,c->model->pan_max);
        enc16(b,actual_tilt(c),c->model->tilt_lo,c->model->tilt_hi);
        if(cmd[3]=='V') snprintf(out,outn,"aPTV%s%s",a,b);
        else snprintf(out,outn,"aPTD%s%s%03X%03X%03X",a,b,
            (unsigned)lround(c->zoom*4095),(unsigned)lround(c->focus*4095),
            (unsigned)lround(c->iris*4095));
    } else if(cmd[0]=='#'&&cmd[1]=='R'&&L==4&&isdigit((uint8_t)cmd[2])){
        int n=atoi(cmd+2);
        if(n<0||n>=c->model->presets||n>99||!c->presets[n].used){snprintf(out,outn,"eR3:R");goto done;}
        Preset *p=&c->presets[n];
        c->vel[0]=c->vel[1]=c->vel[2]=c->vel[3]=0;
        if(c->freeze_preset){c->frozen=true;c->frozen_pan=c->pan;
            c->frozen_tilt=c->tilt;c->frozen_zoom=c->zoom;}
        start_target(p->pan,p->tilt,true,p->zoom,c->preset_speed);
        c->focus=p->focus;c->iris=p->iris;c->last_preset=n;
        int ii=image_index_by_name(p->image); if(ii>=0)c->image_idx=ii;
        snprintf(out,outn,"s%02d",n);
    } else if(cmd[0]=='#'&&cmd[1]=='M'&&L==4&&isdigit((uint8_t)cmd[2])){
        int n=atoi(cmd+2);
        if(n<0||n>=c->model->presets||n>99){snprintf(out,outn,"eR3:M");goto done;}
        Preset *p=&c->presets[n]; memset(p,0,sizeof *p); p->used=true;
        p->pan=c->pan;p->tilt=c->tilt;p->zoom=c->zoom;p->focus=c->focus;p->iris=c->iris;
        snprintf(p->image,sizeof p->image,"%s",g_images[c->image_idx].name);
        c->last_preset=n; save_presets();
        snprintf(out,outn,"m%02d",n);
    } else if(cmd[0]=='#'&&cmd[1]=='C'&&L==4&&isdigit((uint8_t)cmd[2])){
        int n=atoi(cmd+2); if(0<=n&&n<=99)c->presets[n].used=false;
        save_presets(); snprintf(out,outn,"c%s",cmd+2);
    } else if(!strcmp(cmd,"#S")){
        if(c->last_preset>=0)snprintf(out,outn,"s%02d",c->last_preset);
        else snprintf(out,outn,"s--");
    } else if(!strcmp(cmd,"#O1")||!strcmp(cmd,"#O0")){
        c->power=cmd[2]=='1';
        if(!c->power){c->vel[0]=c->vel[1]=c->vel[2]=c->vel[3]=0;
            c->traj=false;c->settle=false;c->act_vel[0]=c->act_vel[1]=0;}
        snprintf(out,outn,"o%c",cmd[2]);

    } else if((!strncmp(cmd,"#P",2)||!strncmp(cmd,"#T",2))&&L==4&&isdigit((uint8_t)cmd[2])){
        /* #Pnn pan speed / #Tnn tilt speed */
        c->traj=false;c->settle=false;
        if(cmd[1]=='P')c->vel[0]=speed_of(cmd+2); else c->vel[1]=speed_of(cmd+2);
        snprintf(out,outn,"%c%s",tolower(cmd[1]),cmd+2);
    } else if(!strncmp(cmd,"#I",2)&&L==4){
        c->iris=clampd(c->iris+(atoi(cmd+2)-50)/49.0*0.1,0,1);
        snprintf(out,outn,"i%s",cmd+2);
    } else if(!strcmp(cmd,"#D1")||!strcmp(cmd,"#D0")){
        c->af=cmd[2]=='1'; snprintf(out,outn,"d%c",cmd[2]);
    } else if(!strcmp(cmd,"#QAF")) snprintf(out,outn,"d%d",c->af);
    else if(!strncmp(cmd,"#APZ",4)&&L>=15){
        /* absolute pan/tilt/zoom: #APZ + pan4 + tilt4 + zoom3 */
        double tp=dec16(cmd+4,-c->model->pan_max,c->model->pan_max);
        double tt=dec16(cmd+8,c->model->tilt_lo,c->model->tilt_hi);
        double tz=clampd(strtol(cmd+12,NULL,16)/4095.0,0,1);
        c->vel[0]=c->vel[1]=0;
        start_target(tp,tt,true,tz,c->preset_speed);
        snprintf(out,outn,"aPZ%.11s",cmd+4);
    } else if(!strncmp(cmd,"#UPVS",5)&&L==7){
        /* preset speed index 00..99 -> fraction of model max */
        c->preset_speed_idx=atoi(cmd+5);
        c->preset_speed=fmax(1.0,c->preset_speed_idx/99.0*c->model->max_speed);
        snprintf(out,outn,"uPVS%s",cmd+5);
    } else if(!strcmp(cmd,"#QPVS")) snprintf(out,outn,"uPVS%02d",c->preset_speed_idx);
    else if(!strncmp(cmd,"#VSW",4)&&L==6){
        /* video output select stub: 00=SDI 01=HDMI 02=IP; error if absent */
        int v=atoi(cmd+4);
        if(v==0&&!c->model->sdi) snprintf(out,outn,"eR1:SDI");
        else snprintf(out,outn,"vSW%s",cmd+4);
    } else if(!strcmp(cmd,"#QNDI")){
        if(c->model->ndi) snprintf(out,outn,"oNDI:1");
        else snprintf(out,outn,"eR1:NDI");
    } else if(!strcmp(cmd,"#QSDI")){
        if(c->model->sdi) snprintf(out,outn,"oSDI:1");
        else snprintf(out,outn,"eR1:SDI");
    } else if(!strcmp(cmd,"#OST")){
        snprintf(out,outn,"oST:%s",c->traj?"moving":"stopped");

    } else if(!strncmp(cmd,"#TAE",4)&&L==5){
        c->tally_enable=cmd[4]=='1'; snprintf(out,outn,"tAE%c",cmd[4]);
    } else if(!strncmp(cmd,"#DA",3)&&L==4){
        c->tally=cmd[3]=='1'&&c->tally_enable?1:0;
        snprintf(out,outn,"dA%c",cmd[3]);
    } else if(!strncmp(cmd,"#TAA",4)){
        snprintf(out,outn,"tAA:%d%d",c->tally_enable,c->tally);
    } else if(!strncmp(cmd,"#HV",3)&&L>=12){
        /* PTZF velocity bulk: #HV1 + pan2 tilt2 zoom2 focus2 (50=stop) */
        char a[3]={0};
        c->traj=false;c->settle=false;
        memcpy(a,cmd+4,2);c->vel[0]=speed_of(a);
        memcpy(a,cmd+6,2);c->vel[1]=speed_of(a);
        memcpy(a,cmd+8,2);c->vel[2]=(atoi(a)-50)/49.0*0.25;
        memcpy(a,cmd+10,2);c->vel[3]=(atoi(a)-50)/49.0*0.25;
        snprintf(out,outn,"hV%c%.8s",cmd[3],cmd+4);
    } else if(!strncmp(cmd,"#HA1",4)&&L>=18){
        /* PTZF absolute: pan4 tilt4 zoom3 focus3 */
        double tp=dec16(cmd+4,-c->model->pan_max,c->model->pan_max);
        double tt=dec16(cmd+8,c->model->tilt_lo,c->model->tilt_hi);
        double tz=clampd(strtol(cmd+12,NULL,16)/4095.0,0,1);
        char fb[4];memcpy(fb,cmd+15,3);fb[3]=0;
        c->focus=clampd(strtol(fb,NULL,16)/4095.0,0,1);
        c->vel[0]=c->vel[1]=0;
        start_target(tp,tt,true,tz,c->preset_speed);
        snprintf(out,outn,"hA1%.15s",cmd+4);
    } else if(!strcmp(cmd,"#PTG")){
        snprintf(out,outn,"aPTG%02X%02X%02X%02X",c->gain,c->colortemp,
                 c->shutter,c->nd_filter);
    } else if(!strncmp(cmd,"#PE",3)&&L==5){
        int n=atoi(cmd+3);
        snprintf(out,outn,"pE%02d:%d",n,
                 (n>=0&&n<100&&c->presets[n].used)?1:0);
    } else if(!strcmp(cmd,"#RER")) snprintf(out,outn,"oER:0");
    else if(!strncmp(cmd,"#PRF",4)&&L==5){
        c->freeze_preset=cmd[4]=='1'; snprintf(out,outn,"pRF%c",cmd[4]);
    } else if(!strncmp(cmd,"#PST",4)&&L==5){
        /* preset speed table 0=Slow 1=Mid 2=Fast */
        int v=cmd[4]-'0';
        double f=v==0?0.25:v==1?0.5:1.0;
        c->preset_speed=f*c->model->max_speed;
        snprintf(out,outn,"pST%c",cmd[4]);
    } else if(!strcmp(cmd,"#INS")||!strncmp(cmd,"#INS",4)){
        snprintf(out,outn,"iNS:%s",L>4?cmd+4:"0");
    } else snprintf(out,outn,"eR1:%.3s",cmd[0]=='#'?cmd+1:cmd);
done:
    pthread_mutex_unlock(&c->lock);
}

/* aw_cam Q/X parameters, table-driven: Qxx query -> Oxx:value,
 * Xxx:value set -> Oxx:value. Ranges are emulator approximations. */
typedef struct { const char *code; int *field; int lo, hi; } CamParam;
static CamParam *cam_params(int *count){
    static CamParam tbl[16];
    Camera *c=&g_cam;
    CamParam init[]={
      {"SF",&c->scene,1,4},{"AF",&c->af,0,1},{"AW",&c->wb,0,5},
      {"SH",&c->shutter,0,20},{"GN",&c->gain,0,36},
      {"BR",&c->brightness,0,100},{"DT",&c->detail,0,100},
      {"PE",&c->pedestal,0,100},{"CG",&c->colortemp,0,64},
      {"AT",&c->tracking_on,0,1},{"AI",&c->auto_iris,0,1},
      {"ND",&c->nd_filter,0,4},{"GM",&c->gamma,0,8},
      {"TA",&c->tally,0,2},
    };
    memcpy(tbl,init,sizeof init);
    *count=sizeof init/sizeof *init;
    return tbl;
}
static bool aw_cam_param(const char *cmd,char *out,size_t outn){
    if(strlen(cmd)<3||(cmd[0]!='Q'&&cmd[0]!='X')) return false;
    int n; CamParam *tbl=cam_params(&n);
    for(int i=0;i<n;i++){
        if(strncmp(cmd+1,tbl[i].code,2)) continue;
        pthread_mutex_lock(&g_cam.lock);
        if(cmd[0]=='X'){
            if(cmd[3]!=':'){pthread_mutex_unlock(&g_cam.lock);return false;}
            int v=atoi(cmd+4);
            if(!strcmp(tbl[i].code,"AT")&&!g_cam.model->tracking){
                snprintf(out,outn,"ER1:AT");
                pthread_mutex_unlock(&g_cam.lock); return true;
            }
            *tbl[i].field=(int)clampd(v,tbl[i].lo,tbl[i].hi);
        }
        snprintf(out,outn,"O%s:%d",tbl[i].code,*tbl[i].field);
        pthread_mutex_unlock(&g_cam.lock);
        return true;
    }
    return false;
}
static void aw_cam(const char *cmd,char *out,size_t outn){
    Camera *c=&g_cam;
    if(!strncmp(cmd,"XSF:",4)){
        pthread_mutex_lock(&c->lock); c->scene=atoi(cmd+4);
        snprintf(out,outn,"OSF:%d",c->scene); pthread_mutex_unlock(&c->lock); notify_event(out);
    } else if(!strcmp(cmd,"QID")) snprintf(out,outn,"OID:%s",c->model->name);
    else if(!strcmp(cmd,"QSV")) snprintf(out,outn,"OSV:emulator-2.0-c-%s",c->model->name);
    else if(!strcmp(cmd,"OER")) snprintf(out,outn,"OER:0");
    else if(!strncmp(cmd,"XTA:",4)){
        pthread_mutex_lock(&c->lock);
        c->tally=(int)clampd(atoi(cmd+4),0,2);
        snprintf(out,outn,"OTA:%d",c->tally); pthread_mutex_unlock(&c->lock);
    } else if(!strcmp(cmd,"QTA")){
        pthread_mutex_lock(&c->lock); snprintf(out,outn,"OTA:%d",c->tally);
        pthread_mutex_unlock(&c->lock);

    } else if(!strncmp(cmd,"OS",2)&&strlen(cmd)>=7&&cmd[3]==':'&&cmd[6]==':'){
        /* OSJ:A8:value / OSI:20:value ... generic setting store.
         * Query form QSJ:A8 handled below. */
        char code[8]; snprintf(code,sizeof code,"%.6s",cmd);
        pthread_mutex_lock(&c->lock);
        int v=atoi(cmd+7), found=-1;
        for(int i=0;i<c->n_osx;i++) if(!strcmp(c->osx[i].code,code))found=i;
        if(found<0&&c->n_osx<128){found=c->n_osx++;
            snprintf(c->osx[found].code,8,"%s",code);}
        if(found>=0)c->osx[found].value=v;
        /* preset accel/S-curve/scope wiring (UE80 items) */
        if(!strcmp(code,"OSJ:A8")) c->accel=90.0+v*10.0;
        if(!strcmp(code,"OSJ:A9")||!strcmp(code,"OSJ:AA")) c->jerk=900.0+v*100.0;
        if(!strcmp(code,"OSE:71")) c->preset_scope=v;
        snprintf(out,outn,"%s:%d",code,v);
        pthread_mutex_unlock(&c->lock);
        notify_event(out);
    } else if(!strncmp(cmd,"QS",2)&&strlen(cmd)>=6&&cmd[3]==':'){
        char code[8]; snprintf(code,sizeof code,"O%.5s",cmd+1);
        pthread_mutex_lock(&c->lock); int v=0;
        for(int i=0;i<c->n_osx;i++) if(!strcmp(c->osx[i].code,code))v=c->osx[i].value;
        snprintf(out,outn,"%s:%d",code,v);
        pthread_mutex_unlock(&c->lock);
    } else if(!strcmp(cmd,"TLR")||!strcmp(cmd,"TLG")||!strcmp(cmd,"TLY")){
        pthread_mutex_lock(&c->lock);
        c->tally=!strcmp(cmd,"TLR")?1:!strcmp(cmd,"TLG")?2:2;
        if(!c->tally_enable)c->tally=0;
        snprintf(out,outn,"%s:%d",cmd,c->tally);
        pthread_mutex_unlock(&c->lock);
    } else if(!strncmp(cmd,"OGU:",4)||!strcmp(cmd,"QGU")){
        pthread_mutex_lock(&c->lock);
        if(cmd[0]=='O')c->gain=(int)clampd(atoi(cmd+4),0,36);
        snprintf(out,outn,"OGU:%d",c->gain); pthread_mutex_unlock(&c->lock);
    } else if(!strncmp(cmd,"OFT:",4)||!strcmp(cmd,"QFT")){
        pthread_mutex_lock(&c->lock);
        if(cmd[0]=='O')c->nd_filter=(int)clampd(atoi(cmd+4),0,4);
        snprintf(out,outn,"OFT:%d",c->nd_filter); pthread_mutex_unlock(&c->lock);
    } else if(!strncmp(cmd,"OAW:",4)||!strcmp(cmd,"QAW")){
        pthread_mutex_lock(&c->lock);
        if(cmd[0]=='O')c->wb=(int)clampd(atoi(cmd+4),0,5);
        snprintf(out,outn,"OAW:%d",c->wb); pthread_mutex_unlock(&c->lock);
    } else if(!strcmp(cmd,"OWS")||!strcmp(cmd,"OAS")){
        /* AWB/ABB: accept now, completion via event push */
        snprintf(out,outn,"%s:1",cmd); notify_event(out);
    } else if(!strncmp(cmd,"ODT:",4)||!strcmp(cmd,"QDT")){
        pthread_mutex_lock(&c->lock);
        if(cmd[0]=='O')c->detail=(int)clampd(atoi(cmd+4),0,100);
        snprintf(out,outn,"ODT:%d",c->detail); pthread_mutex_unlock(&c->lock);
    } else if(!strncmp(cmd,"DCB:",4)){
        snprintf(out,outn,"DCB:%s",cmd+4);
    } else if(cmd[0]=='#') aw_ptz(cmd,out,outn);
    else if(aw_cam_param(cmd,out,outn)) { /* table-driven Q/X */ }
    else if(!strcmp(cmd,"QPT")) snprintf(out,outn,"OPT:%s-%s",
        c->model->family?"i-PRO":"AW",c->model->drive?"gear":"direct");
    else snprintf(out,outn,"ER1:%.3s",cmd);
}

/* ---------------- snapshot: crop/scale still -> BMP ---------------- */
/* The still is the "scene". Pan/tilt move the crop window, zoom
 * shrinks it (max 8x crop; beyond that a still has no detail).
 * Output 640x360 24-bit BMP: no encoder needed, browsers show it. */
static uint8_t *render_bmp(size_t *out_len){
    Camera *c=&g_cam;
    pthread_mutex_lock(&c->lock);
    Image *im=&g_images[c->image_idx];
    double pan=c->frozen?c->frozen_pan:actual_pan(c);
    double tilt=c->frozen?c->frozen_tilt:actual_tilt(c);
    double zoom=c->frozen?c->frozen_zoom:c->zoom; int tally=c->tally;
    pthread_mutex_unlock(&c->lock);
    const int W=640,H=360;
    double frac=1.0/(1.0+zoom*7.0);
    int cw=(int)(im->w*frac), ch=(int)(im->h*frac);
    if(cw<16)cw=16;
    if(ch<16)ch=16;
    if(cw>im->w)cw=im->w;
    if(ch>im->h)ch=im->h;
    double fx=0.5+pan/(2*c->model->pan_max)*0.8;
    double fy=0.5-(tilt-(c->model->tilt_lo+c->model->tilt_hi)/2)/
              (c->model->tilt_hi-c->model->tilt_lo)*0.8;
    int x0=(int)clampd(fx*im->w-cw/2,0,im->w-cw);
    int y0=(int)clampd(fy*im->h-ch/2,0,im->h-ch);
    int row=((W*3+3)/4)*4;
    size_t total=54+(size_t)row*H;
    uint8_t *buf=(uint8_t*)calloc(1,total); if(!buf)return NULL;
    buf[0]='B';buf[1]='M';
    /* BMP header fields are unaligned: write via memcpy (no UB). */
    { uint32_t v=(uint32_t)total; memcpy(buf+2,&v,4); }
    { uint32_t v=54; memcpy(buf+10,&v,4); }
    { uint32_t v=40; memcpy(buf+14,&v,4); }
    { int32_t v=W; memcpy(buf+18,&v,4); }
    { int32_t v=H; memcpy(buf+22,&v,4); }
    { uint16_t v=1; memcpy(buf+26,&v,2); }
    { uint16_t v=24; memcpy(buf+28,&v,2); }
    { uint32_t v=(uint32_t)(row*H); memcpy(buf+34,&v,4); }
    for(int y=0;y<H;y++){
        int sy=y0+(H-1-y)*ch/H;
        uint8_t *dst=buf+54+(size_t)y*row;
        for(int x=0;x<W;x++){
            int sx=x0+x*cw/W;
            const uint8_t *src=im->rgb+((size_t)sy*im->w+sx)*3;
            dst[x*3]=src[2];dst[x*3+1]=src[1];dst[x*3+2]=src[0];
        }
    }
    if(tally){ /* top bar: red/green, BMP rows are bottom-up */
        for(int y=H-6;y<H;y++){ uint8_t *dst=buf+54+(size_t)y*row;
            for(int x=0;x<W;x++){dst[x*3]=tally==2?0:0;
                dst[x*3+1]=tally==2?200:0; dst[x*3+2]=tally==1?255:0;} }
    }
    *out_len=total; return buf;
}
static void state_json(char *out,size_t n){
    Camera *c=&g_cam; pthread_mutex_lock(&c->lock);
    bool moving=c->traj||c->settle||fabs(c->act_vel[0])>0.01||fabs(c->act_vel[1])>0.01
        ||c->vel[0]||c->vel[1]||c->vel[2]||c->vel[3];
    char lp[16];
    if(c->last_preset>=0)snprintf(lp,sizeof lp,"%d",c->last_preset);
    else snprintf(lp,sizeof lp,"null");
    int w=snprintf(out,n,
      "{\"emulator\": true, \"model\": \"%s\", \"power\": %s, "
      "\"pan_deg\": %.3f, \"tilt_deg\": %.3f, \"zoom\": %.4f, \"zoom_x\": %.2f, "
      "\"focus\": %.4f, \"iris\": %.4f, \"tally\": %d, \"scene\": %d, "
      "\"moving\": %s, \"drive\": \"%s\", \"backlash_deg\": %.3f, "
      "\"pan_vel_deg_s\": %.3f, \"tilt_vel_deg_s\": %.3f, \"settling\": %s, "
      "\"last_preset\": %s, \"image\": \"%s\", \"rtsp_publish\": %s, \"ffmpeg_pid\": %d, \"presets\": [",
      c->model->name,c->power?"true":"false",actual_pan(c),actual_tilt(c),c->zoom,
      1+c->zoom*(c->model->zoom_x-1),c->focus,c->iris,c->tally,c->scene,
      moving?"true":"false",c->model->drive?"gear":"direct",
      c->model->drive?0.12:0.0,c->act_vel[0],c->act_vel[1],
      c->settle?"true":"false",
      lp,g_images[c->image_idx].name, c->rtsp_publish?"true":"false", (int)c->ffmpeg_pid);
    bool first=true;
    for(int i=0;i<100&&w<(int)n-8;i++) if(c->presets[i].used){
        w+=snprintf(out+w,n-w,"%s%d",first?"":", ",i); first=false;
    }
    w+=snprintf(out+w,n-w,"], \"physics\": {\"mount\": \"%s\", "
      "\"mount_pitch_deg\": %.2f, \"mount_roll_deg\": %.2f, "
      "\"carrier\": \"%s\", \"cmd_pan_deg\": %.3f, \"cmd_tilt_deg\": %.3f, "
      "\"droop_pan_deg\": %.4f, \"droop_tilt_deg\": %.4f, "
      "\"offset_pan_deg\": %.4f, \"offset_tilt_deg\": %.4f, "
      "\"gravity_torque_nm\": %.4f, \"disturb_torque_pan_nm\": %.4f, "
      "\"disturb_torque_tilt_nm\": %.4f, \"current_a\": %.3f, "
      "\"mass_kg\": %.2f, \"inertia_kgm2\": %.4f, \"torque_nm\": %.2f, "
      "\"friction\": %.3f, \"sine_amp\": %.3f, \"sine_freq\": %.3f, "
      "\"carrier_state\": \"%s\", \"carrier_moving\": %s, "
      "\"carrier_speed_kmh\": %.2f, \"carrier_target_speed_kmh\": %.2f, "
      "\"carrier_speed_range_kmh\": [%.1f, %.1f], "
      "\"carrier_next_event_in_sec\": %.2f, \"carrier_cycle\": %d, "
      "\"carrier_move_prob\": %.3f, \"carrier_long_accel_m_s2\": %.3f}}",
      c->mount,c->mount_pitch,c->mount_roll,c->carrier,c->pan,c->tilt,
      c->droop_deg[0],c->droop_deg[1],c->phys_off[0],c->phys_off[1],
      c->grav_torque_nm,c->disturb_torque_nm[0],c->disturb_torque_nm[1],
      c->current_a,c->model->mass_kg,c->model->inertia_kgm2,
      c->model->torque_nm,c->model->drive?0.15:0.03,
      c->sine_amp,c->sine_freq,
      !strcmp(c->carrier,"static")?"static":
        (c->carrier_speed>0.5?(c->carrier_target_speed>c->carrier_speed+0.5
          ?"accelerating":(c->carrier_target_speed<c->carrier_speed-0.5
          ?"braking":"cruising")):"stopped"),
      c->carrier_moving?"true":"false",c->carrier_speed,
      c->carrier_target_speed,c->carrier_speed_min,c->carrier_speed_max,
      fmax(0,c->carrier_next_in-c->carrier_timer),c->carrier_cycle,
      c->carrier_move_prob,c->carrier_long_accel);
    (void)w;
    pthread_mutex_unlock(&c->lock);
}

/* ---------------- HTTP ---------------- */
static bool send_all(socket_t fd,const void *buf,size_t n){
    const uint8_t *p=(const uint8_t*)buf;
    while(n){ ssize_t r=send(fd,(const char*)p,(int)n,PTZ_MSG_NOSIGNAL);
        if(r<=0) return false;
        p+=r; n-=(size_t)r; }
    return true;
}
static void send_resp(socket_t fd,int code,const char *ctype,const void *body,size_t n){
    char hdr[512];
    int hl=snprintf(hdr,sizeof hdr,
      "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
      "Connection: close\r\n\r\n",code,code==200?"OK":"Error",ctype,n);
    send_all(fd,hdr,(size_t)hl); if(n)send_all(fd,body,n);
}
static void url_decode(char *s){
    char *r=s,*w=s;
    while(*r){ if(*r=='%'&&isxdigit((uint8_t)r[1])&&isxdigit((uint8_t)r[2])){
            char h[3]={r[1],r[2],0}; *w++=(char)strtol(h,NULL,16); r+=3; }
        else if(*r=='+'){*w++=' ';r++;} else *w++=*r++; }
    *w=0;
}
static bool query_get(const char *q,const char *key,char *out,size_t n){
    size_t kl=strlen(key);
    for(const char *p=q;p&&*p;){
        if(!strncmp(p,key,kl)&&p[kl]=='='){
            const char *v=p+kl+1; size_t L=strcspn(v,"&");
            if(L>=n)L=n-1;
            memcpy(out,v,L); out[L]=0; url_decode(out); return true;
        }
        p=strchr(p,'&'); if(p)p++;
    }
    return false;
}
static void serve_video(socket_t fd,const char *range_hdr){
    Camera *c=&g_cam;
    if(!c->video_path){const char*m="no video configured (--video)\n";
        send_resp(fd,404,"text/plain",m,strlen(m));return;}
    FILE *f=fopen(c->video_path,"rb");
    if(!f){ fprintf(stderr,"serve_video %s: %s\n",
                    c->video_path,strerror(errno));
            const char*m="video file not found\n";
            send_resp(fd,404,"text/plain",m,strlen(m)); return; }
    fseek(f,0,SEEK_END); long size=ftell(f);
    long start=0,end=size-1; int code=200;
    if(range_hdr){
        const char *p=strstr(range_hdr,"bytes=");
        if(p){ long a=-1,b=-1;
            if(sscanf(p+6,"%ld-%ld",&a,&b)>=1&&a>=0){start=a;if(b>=a)end=b;code=206;}
        }
    }
    if(end>=size)end=size-1;
    if(start>end){fclose(f);send_resp(fd,416,"text/plain","",0);return;}
    char hdr[640];
    int hl=snprintf(hdr,sizeof hdr,
      "HTTP/1.1 %d %s\r\nContent-Type: video/mp4\r\nAccept-Ranges: bytes\r\n"
      "Content-Length: %ld\r\n%sConnection: close\r\n\r\n",
      code,code==206?"Partial Content":"OK",end-start+1,
      code==206?"":"");
    if(code==206){ /* insert Content-Range before final CRLF */
        hl=snprintf(hdr,sizeof hdr,
          "HTTP/1.1 206 Partial Content\r\nContent-Type: video/mp4\r\n"
          "Accept-Ranges: bytes\r\nContent-Range: bytes %ld-%ld/%ld\r\n"
          "Content-Length: %ld\r\nConnection: close\r\n\r\n",
          start,end,size,end-start+1);
    }
    send_all(fd,hdr,(size_t)hl);
    fseek(f,start,SEEK_SET);
    uint8_t buf[65536]; long left=end-start+1;
    while(left>0){ size_t want=left<(long)sizeof buf?(size_t)left:sizeof buf;
        size_t r=fread(buf,1,want,f); if(!r)break;
        if(!send_all(fd,buf,r))break;
        left-=(long)r; }
    fclose(f);
}

/* Case-insensitive substring search (strcasestr is POSIX-only). */
static const char *find_ci(const char *hay, const char *needle){
    size_t nl=strlen(needle);
    for(const char *p=hay;*p;p++){
        size_t i=0;
        while(i<nl && p[i]
              && tolower((uint8_t)p[i])==tolower((uint8_t)needle[i])) i++;
        if(i==nl) return p;
    }
    return NULL;
}
/* Read one HTTP request: headers plus Content-Length body, however
 * the packets arrive. Bounded size and receive timeout.  A body
 * larger than the request buffer (and in any case over 1 MiB) is
 * rejected with -1 instead of being silently truncated: CGI and
 * /physics bodies are small, so a huge Content-Length is a bug or
 * an attack, never a request worth half-processing. */
static ssize_t read_request(socket_t fd, char *req, size_t cap){
#if defined(_WIN32)
    DWORD tmo=2000;
    setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,(const char*)&tmo,sizeof tmo);
#else
    struct timeval tmo={2,0};
    setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&tmo,sizeof tmo);
#endif
    size_t used=0;
    while(used+1<cap){
        ssize_t r=recv(fd,req+used,(int)(cap-1-used),0);
        if(r<=0) break;
        used+=(size_t)r; req[used]=0;
        const char *hdr_end=strstr(req,"\r\n\r\n");
        int sep=4;
        if(!hdr_end){ hdr_end=strstr(req,"\n\n"); sep=2; }
        if(hdr_end){
            long body_len=0;
            const char *cl=find_ci(req,"Content-Length:");
            if(cl && cl<hdr_end){
                char *end=NULL; errno=0;
                body_len=strtol(cl+15,&end,10);
                if(errno==ERANGE || end==cl+15 || body_len<0
                   || body_len>(1L<<20)){
                    req[0]=0; return -1; }
            }
            size_t want=(size_t)(hdr_end-req)+(size_t)sep+(size_t)body_len;
            if(want>=cap){ req[0]=0; return -1; }
            if(used>=want) break;
        }
    }
    req[used]=0;
    return (ssize_t)used;
}
static void *conn_thread(void *arg){
    socket_t fd=(socket_t)(intptr_t)arg;
    char req[8192]; ssize_t r=read_request(fd,req,sizeof req);
    if(r<=0){close_socket(fd);return NULL;}
    char method[16],path[2048];
    if(sscanf(req,"%15s %2047s",method,path)!=2){close_socket(fd);return NULL;}
    char *q=strchr(path,'?'); const char *query="";
    if(q){*q=0;query=q+1;}
    char cmd[512],out[8192];
    /* g_cam.model is immutable after startup (see locking note at
     * g_cam), so the family checks below need no lock; every mutable
     * field further down is touched under g_cam.lock. */
    if(!strcmp(path,"/cgi-bin/aw_ptz")||!strcmp(path,"/cgi-bin/aw_cam")){
        if(g_cam.model->family!=0){
            send_resp(fd,404,"text/plain","ER2:not-aw-model",16);
            close_socket(fd); return NULL;
        }
        if(!query_get(query,"cmd",cmd,sizeof cmd))cmd[0]=0;
        if(path[9]=='p')aw_ptz(cmd,out,sizeof out); else aw_cam(cmd,out,sizeof out);
        send_resp(fd,200,"text/plain",out,strlen(out));

    } else if(!strcmp(path,"/cgi-bin/camctrl")||!strcmp(path,"/cgi-bin/campos")||
              !strcmp(path,"/cgi-bin/getinfo")){
        /* i-PRO CGI family (WV models). AW models: not supported. */
        if(g_cam.model->family!=1){
            send_resp(fd,404,"text/plain","ER2:not-ipro-model",18);
        } else if(!strcmp(path,"/cgi-bin/getinfo")){
            snprintf(out,sizeof out,"model=%s\r\npan_range=-%d..%d\r\nzoom=%dx\r\npresets=%d\r\n",
                     g_cam.model->name,(int)g_cam.model->pan_max,
                     (int)g_cam.model->pan_max,(int)g_cam.model->zoom_x,
                     g_cam.model->presets);
            send_resp(fd,200,"text/plain",out,strlen(out));
        } else if(!strcmp(path,"/cgi-bin/campos")){
            pthread_mutex_lock(&g_cam.lock);
            snprintf(out,sizeof out,"pan=%.2f&tilt=%.2f&zoom=%.1f&preset=%d\r\n",
                     g_cam.pan,g_cam.tilt,1+g_cam.zoom*(g_cam.model->zoom_x-1),
                     g_cam.last_preset);
            pthread_mutex_unlock(&g_cam.lock);
            send_resp(fd,200,"text/plain",out,strlen(out));
        } else { /* camctrl: pan/tilt/zoom/focus/preset/stop params */
            char v[128];
            pthread_mutex_lock(&g_cam.lock);
            if(query_get(query,"preset",v,sizeof v)){
                int nn=atoi(v);
                if(nn>=0&&nn<g_cam.model->presets&&nn<100&&g_cam.presets[nn].used){
                    Preset *pr=&g_cam.presets[nn];
                    start_target(pr->pan,pr->tilt,true,pr->zoom,g_cam.preset_speed);
                    g_cam.last_preset=nn;
                }
            }
            if(query_get(query,"pan",v,sizeof v)||query_get(query,"tilt",v,sizeof v)){
                double tp=g_cam.pan,tt=g_cam.tilt; char v2[128];
                if(query_get(query,"pan",v,sizeof v))tp=atof(v);
                if(query_get(query,"tilt",v2,sizeof v2))tt=atof(v2);
                start_target(clampd(tp,-g_cam.model->pan_max,g_cam.model->pan_max),
                             clampd(tt,g_cam.model->tilt_lo,g_cam.model->tilt_hi),
                             false,0,g_cam.preset_speed);
            }
            if(query_get(query,"zoom",v,sizeof v))
                g_cam.zoom=clampd((atof(v)-1)/(g_cam.model->zoom_x-1),0,1);
            if(query_get(query,"focus",v,sizeof v)) g_cam.focus=clampd(atof(v),0,1);
            if(query_get(query,"stop",v,sizeof v)){
                g_cam.traj=false;g_cam.vel[0]=g_cam.vel[1]=0;
            }
            pthread_mutex_unlock(&g_cam.lock);
            send_resp(fd,200,"text/plain","OK\r\n",4);
        }

    } else if(!strcmp(path,"/cgi-bin/event")){
        char v[128];
        if(query_get(query,"connect",v,sizeof v)&&!strcmp(v,"start")){
            char pv[32]="31004"; query_get(query,"my_port",pv,sizeof pv);
            struct sockaddr_in peer; socklen_t pl2=sizeof peer;
            getpeername(fd,(struct sockaddr*)&peer,&pl2);
            peer.sin_port=htons((uint16_t)atoi(pv));
            socket_t efd=socket(AF_INET,SOCK_STREAM,0);
            pthread_mutex_lock(&g_event_lock);
            if(g_event_fd>=0){close(g_event_fd);g_event_fd=-1;}
            if(connect(efd,(struct sockaddr*)&peer,sizeof peer)==0)
                g_event_fd=efd; else close_socket(efd);
            pthread_mutex_unlock(&g_event_lock);
            send_resp(fd,204,"text/plain","",0);
        } else {
            pthread_mutex_lock(&g_event_lock);
            if(g_event_fd>=0){close(g_event_fd);g_event_fd=-1;}
            pthread_mutex_unlock(&g_event_lock);
            send_resp(fd,204,"text/plain","",0);
        }
    } else if(!strcmp(path,"/live/camdata.html")){
        Camera *c=&g_cam; pthread_mutex_lock(&c->lock);
        int w=snprintf(out,sizeof out,
          "model=%s\npan=%.3f\ntilt=%.3f\nzoom=%.4f\nfocus=%.4f\niris=%.4f\n"
          "tally=%d\nscene=%d\ngain=%d\nwb=%d\nshutter=%d\nnd=%d\ndetail=%d\n"
          "title=%s\nstream_mode=%s\nimage=%s\n",
          c->model->name,c->pan,c->tilt,c->zoom,c->focus,c->iris,c->tally,
          c->scene,c->gain,c->wb,c->shutter,c->nd_filter,c->detail,
          c->title,c->stream_mode,g_images[c->image_idx].name);
        for(int i=0;i<c->n_osx&&w<(int)sizeof out-32;i++)
            w+=snprintf(out+w,sizeof out-w,"%s=%d\n",c->osx[i].code,c->osx[i].value);
        pthread_mutex_unlock(&c->lock);
        send_resp(fd,200,"text/html",out,strlen(out));
    } else if(!strcmp(path,"/cgi-bin/getuid")){
        send_resp(fd,200,"text/plain","uid=0\n",6);
    } else if(!strcmp(path,"/cgi-bin/get_capability")){
        snprintf(out,sizeof out,
          "model=%s\nfamily=%s\nzoom=%dx\npresets=%d\nndi=%d\nsdi=%d\ntracking=%d\n",
          g_cam.model->name,g_cam.model->family?"i-PRO":"AW",
          (int)g_cam.model->zoom_x,g_cam.model->presets,
          g_cam.model->ndi,g_cam.model->sdi,g_cam.model->tracking);
        send_resp(fd,200,"text/plain",out,strlen(out));
    } else if(!strcmp(path,"/cgi-bin/get_stream_mode")){
        snprintf(out,sizeof out,"stream_mode=%s\n",g_cam.stream_mode);
        send_resp(fd,200,"text/plain",out,strlen(out));
    } else if(!strcmp(path,"/cgi-bin/set_stream_mode")||
              !strcmp(path,"/cgi-bin/set_basic")||
              !strcmp(path,"/cgi-bin/setdata")){
        if(g_cam.auth){
            /* Basic auth check (admin CGI). Digest documented, not done. */
            char expect[256]; /* base64 of user:pass computed by caller
                                  is not available; compare raw header
                                  against precomputed token in --auth
                                  when it starts with "b64:" */
            const char *ah=find_ci(req,"\r\nAuthorization: Basic ");
            bool ok=false;
            if(ah&&!strncmp(g_cam.auth,"b64:",4)){
                ah+=24; size_t L=strcspn(ah,"\r\n");
                ok=strlen(g_cam.auth+4)==L&&!strncmp(ah,g_cam.auth+4,L);
            }
            (void)expect;
            if(!ok){
                const char *h="HTTP/1.1 401 Unauthorized\r\n"
                  "WWW-Authenticate: Basic realm=\"ptz\"\r\n"
                  "Content-Length: 0\r\nConnection: close\r\n\r\n";
                send_all(fd,h,strlen(h)); close_socket(fd); return NULL;
            }
        }
        char v[256];
        pthread_mutex_lock(&g_cam.lock);
        if(query_get(query,"stream_mode",v,sizeof v))
            snprintf(g_cam.stream_mode,sizeof g_cam.stream_mode,"%.31s",v);
        if(query_get(query,"title",v,sizeof v))
            snprintf(g_cam.title,sizeof g_cam.title,"%.63s",v);
        /* generic setdata key=value pairs */
        char qbuf[2048]; snprintf(qbuf,sizeof qbuf,"%s",query);
        for(char *tok=strtok(qbuf,"&");tok;tok=strtok(NULL,"&")){
            char *eq=strchr(tok,'='); if(!eq)continue; *eq=0;
            url_decode(tok); url_decode(eq+1);
            int found=-1;
            for(int i=0;i<g_cam.n_kv;i++)
                if(!strcmp(g_cam.kv[i].key,tok))found=i;
            if(found<0&&g_cam.n_kv<64){found=g_cam.n_kv++;
                snprintf(g_cam.kv[found].key,64,"%s",tok);}
            if(found>=0)snprintf(g_cam.kv[found].value,128,"%s",eq+1);
        }
        pthread_mutex_unlock(&g_cam.lock);
        send_resp(fd,200,"text/plain","OK\n",3);
    } else if(!strcmp(path,"/cgi-bin/getdata")){
        int w=0; pthread_mutex_lock(&g_cam.lock);
        w+=snprintf(out+w,sizeof out-w,"model=%s\ntitle=%s\nstream_mode=%s\n",
                    g_cam.model->name,g_cam.title,g_cam.stream_mode);
        for(int i=0;i<g_cam.n_kv&&w<(int)sizeof out-160;i++)
            w+=snprintf(out+w,sizeof out-w,"%s=%s\n",
                        g_cam.kv[i].key,g_cam.kv[i].value);
        pthread_mutex_unlock(&g_cam.lock);
        send_resp(fd,200,"text/plain",out,strlen(out));
    } else if(!strcmp(path,"/cgi-bin/directctrl")){
        /* i-PRO direct control: rpan/rtilt/rzoom velocity, 204 reply */
        if(g_cam.model->family!=1){
            send_resp(fd,404,"text/plain","ER2:not-ipro-model",18);
        } else {
            char v[64]; pthread_mutex_lock(&g_cam.lock);
            if(query_get(query,"rpan",v,sizeof v))
                g_cam.vel[0]=atof(v)/10.0*g_cam.manual_speed;
            if(query_get(query,"rtilt",v,sizeof v))
                g_cam.vel[1]=atof(v)/10.0*g_cam.manual_speed;
            if(query_get(query,"rzoom",v,sizeof v))
                g_cam.vel[2]=atof(v)/10.0*0.25;
            g_cam.traj=false;
            pthread_mutex_unlock(&g_cam.lock);
            send_resp(fd,204,"text/plain","",0);
        }
    } else if(!strcmp(path,"/cgi-bin/metadata.json")||
              !strcmp(path,"/cgi-bin/adam.cgi")){
        /* metadata skin: no analytics, state only */
        pthread_mutex_lock(&g_cam.lock);
        snprintf(out,sizeof out,
          "{\"model\":\"%s\",\"pan\":%.2f,\"tilt\":%.2f,\"zoom_x\":%.1f,"
          "\"tracking\":%d,\"objects\":[]}",
          g_cam.model->name,g_cam.pan,g_cam.tilt,
          1+g_cam.zoom*(g_cam.model->zoom_x-1),g_cam.tracking_on);
        pthread_mutex_unlock(&g_cam.lock);
        send_resp(fd,200,"application/json",out,strlen(out));
    } else if(!strcmp(path,"/physics")){
        /* emulator-only: POST JSON or GET query to set mount/carrier.
         * Keys: mount, carrier, mount_pitch, mount_roll, accel_x/y/z,
         * sine_amp, sine_freq, vibration, gravity_scale. */
        char body[4096]=""; const char *src=query;
        char *bp=strstr(req,"\r\n\r\n");
        if(bp&&bp[4]){ snprintf(body,sizeof body,"%s",bp+4); src=body; }
        pthread_mutex_lock(&g_cam.lock);
        char v[128];
        struct {const char*k; double*t;} nums[]={
          {"mount_pitch",&g_cam.mount_pitch},{"mount_roll",&g_cam.mount_roll},
          {"accel_x",&g_cam.carrier_accel[0]},{"accel_y",&g_cam.carrier_accel[1]},
          {"accel_z",&g_cam.carrier_accel[2]},{"sine_amp",&g_cam.sine_amp},
          {"sine_freq",&g_cam.sine_freq},{"vibration",&g_cam.vibration},
          {"gravity_scale",&g_cam.gravity_scale},
          {"carrier_speed_min",&g_cam.carrier_speed_min},
          {"carrier_speed_max",&g_cam.carrier_speed_max},
          {"carrier_interval_sec",&g_cam.carrier_interval},
          {"carrier_interval_min",&g_cam.carrier_interval_min},
          {"carrier_interval_max",&g_cam.carrier_interval_max},
          {"carrier_move_prob",&g_cam.carrier_move_prob},
          {"carrier_accel_rate",&g_cam.carrier_accel_rate}};
        for(size_t i=0;i<sizeof nums/sizeof *nums;i++){
            char pat[64]; snprintf(pat,sizeof pat,"\"%s\"",nums[i].k);
            const char *q=strstr(src,pat);
            if(q){ q=strchr(q,':'); if(q)*nums[i].t=strtod(q+1,NULL); }
            else if(query_get(query,nums[i].k,v,sizeof v))*nums[i].t=atof(v);
        }
        const char *strs[2]={"mount","carrier"};
        char *dsts[2]={g_cam.mount,g_cam.carrier};
        for(int i=0;i<2;i++){
            char pat[64]; snprintf(pat,sizeof pat,"\"%s\"",strs[i]);
            const char *q=strstr(src,pat);
            if(q){ q=strchr(q,':'); if(q)q=strchr(q,'"');
                if(q){ const char *e=strchr(q+1,'"');
                    if(e&&(size_t)(e-q-1)<24){memcpy(dsts[i],q+1,e-q-1);
                        dsts[i][e-q-1]=0;} } }
            else if(query_get(query,strs[i],v,sizeof v))
                snprintf(dsts[i],24,"%.23s",v);
        }
        { const char *q=strstr(src,"\"seed\"");
          if(q){q=strchr(q,':'); if(q)g_cam.rng_state=(uint32_t)strtoul(q+1,NULL,10);}
          else if(query_get(query,"seed",v,sizeof v))
              g_cam.rng_state=(uint32_t)strtoul(v,NULL,10);
          if(strstr(src,"carrier_step")||query_get(query,"carrier_step",v,sizeof v))
              carrier_decide(&g_cam); }
        /* carrier presets when sine not explicitly given */
        if(!strstr(src,"sine_amp")&&!query_get(query,"sine_amp",v,sizeof v)){
            if(!strcmp(g_cam.carrier,"vehicle")){g_cam.sine_amp=1.5;g_cam.sine_freq=0.5;}
            else if(!strcmp(g_cam.carrier,"drone")){g_cam.sine_amp=2.5;g_cam.sine_freq=2.0;g_cam.vibration=0.02;}
            else if(!strcmp(g_cam.carrier,"ship")){g_cam.sine_amp=0.8;g_cam.sine_freq=0.1;}
            else if(!strcmp(g_cam.carrier,"static")){g_cam.sine_amp=0;g_cam.vibration=0;}
        }
        pthread_mutex_unlock(&g_cam.lock);
        state_json(out,sizeof out);
        send_resp(fd,200,"application/json",out,strlen(out));
    } else if(!strcmp(path,"/state")){
        state_json(out,sizeof out);
        send_resp(fd,200,"application/json",out,strlen(out));
    } else if(!strcmp(path,"/testimages")){
        int w=snprintf(out,sizeof out,"{\"current\": \"%s\", \"images\": [",
                       g_images[g_cam.image_idx].name);
        for(int i=0;i<g_nimages;i++)
            w+=snprintf(out+w,sizeof out-w,"%s\"%s\"",i?", ":"",g_images[i].name);
        snprintf(out+w,sizeof out-w,"]}");
        send_resp(fd,200,"application/json",out,strlen(out));
    } else if(!strcmp(path,"/testimage")){
        /* emulator-only: /testimage?name=grid or ?index=1 or ?next=1 */
        char v[256]; int idx=-1;
        if(query_get(query,"name",v,sizeof v)) idx=image_index_by_name(v);
        else if(query_get(query,"index",v,sizeof v)) idx=atoi(v);
        else if(query_get(query,"next",v,sizeof v))
            idx=(g_cam.image_idx+1)%g_nimages;
        if(idx<0||idx>=g_nimages){
            snprintf(out,sizeof out,"ER2:no-image");
            send_resp(fd,404,"text/plain",out,strlen(out));
        } else {
            pthread_mutex_lock(&g_cam.lock); g_cam.image_idx=idx;
            pthread_mutex_unlock(&g_cam.lock);
            snprintf(out,sizeof out,"image:%s",g_images[idx].name);
            send_resp(fd,200,"text/plain",out,strlen(out));
        }
    } else if(!strcmp(path,"/snapshot.bmp")||!strcmp(path,"/snapshot.jpg")||
              !strcmp(path,"/snapshot.png")||!strcmp(path,"/cgi-bin/view.cgi")||
              !strcmp(path,"/cgi-bin/camera")||!strcmp(path,"/cgi-bin/jpeg")){
        size_t n; uint8_t *bmp=render_bmp(&n);
        if(bmp){send_resp(fd,200,"image/bmp",bmp,n);free(bmp);}
        else send_resp(fd,500,"text/plain","render failed",13);
    } else if(!strcmp(path,"/stream.mjpg")||!strcmp(path,"/cgi-bin/mjpeg")){
        const char *hdr="HTTP/1.1 200 OK\r\nContent-Type: "
          "multipart/x-mixed-replace; boundary=frame\r\nConnection: close\r\n\r\n";
        send_all(fd,hdr,strlen(hdr));
        for(int i=0;i<150;i++){ /* ~30s at 5fps, client reconnects */
            size_t n; uint8_t *bmp=render_bmp(&n); if(!bmp)break;
            char fh[160]; int fl=snprintf(fh,sizeof fh,
              "--frame\r\nContent-Type: image/bmp\r\nContent-Length: %zu\r\n\r\n",n);
            bool ok=send_all(fd,fh,fl)&&send_all(fd,bmp,n)&&send_all(fd,"\r\n",2);
            free(bmp); if(!ok)break;
            sleep_ms(200);
        }
    } else if(!strcmp(path,"/video.mp4")){
        const char *rh=find_ci(req,"\r\nRange:");
        serve_video(fd,rh?rh+8:NULL);
    } else if(!strcmp(path,"/")){
        snprintf(out,sizeof out,
          "PTZ emulator %s (C)\n/state /testimages /testimage?name=... "
          "/snapshot.bmp /stream.mjpg /video.mp4\n",g_cam.model->name);
        send_resp(fd,200,"text/plain",out,strlen(out));
    } else send_resp(fd,404,"text/plain","not found",9);
    close_socket(fd); return NULL;
}

/* Optional ffmpeg RTSP relay: no encoder in this program. ffmpeg
 * stream-copies either the --video file (looped, realtime) or an
 * upstream --rtsp-source to --rtsp-publish (e.g. a mediamtx server).
 * Off unless --rtsp-publish is given. LAN only; URLs with credentials
 * are accepted but never printed. */
static ptz_pid_t g_ffmpeg_pid = 0;
static void stop_ffmpeg(void){
    if(g_ffmpeg_pid>0){
#if defined(_WIN32)
        HANDLE h=OpenProcess(PROCESS_TERMINATE,FALSE,(DWORD)g_ffmpeg_pid);
        if(h){ TerminateProcess(h,0); CloseHandle(h); }
#else
        kill((pid_t)g_ffmpeg_pid,SIGTERM);
#endif
    }
}
static void on_signal(int sig){ (void)sig; stop_ffmpeg(); _exit(0); }
static int start_ffmpeg_rtsp(void){
    Camera *c=&g_cam;
    if(!c->rtsp_publish) return 0;
    if(strncmp(c->rtsp_publish,"rtsp://",7)){
        fprintf(stderr,"--rtsp-publish must start with rtsp://\n"); return -1; }
    const char *input = c->rtsp_source ? c->rtsp_source : c->video_path;
    if(!input){ fprintf(stderr,"RTSP publish needs --video or --rtsp-source\n"); return -1; }
    const char *ff = c->ffmpeg_path ? c->ffmpeg_path : "ffmpeg";
#if defined(_WIN32)
    char cmdline[4096];
    if(c->rtsp_source)
        snprintf(cmdline,sizeof cmdline,
          "\"%s\" -nostdin -loglevel warning -rtsp_transport tcp -i \"%s\" "
          "-c copy -f rtsp -rtsp_transport tcp \"%s\"",
          ff,input,c->rtsp_publish);
    else
        snprintf(cmdline,sizeof cmdline,
          "\"%s\" -nostdin -loglevel warning -re -stream_loop -1 -i \"%s\" "
          "-c copy -f rtsp -rtsp_transport tcp \"%s\"",
          ff,input,c->rtsp_publish);
    STARTUPINFOA si; PROCESS_INFORMATION pi;
    memset(&si,0,sizeof si); si.cb=sizeof si;
    memset(&pi,0,sizeof pi);
    if(!CreateProcessA(NULL,cmdline,NULL,NULL,FALSE,0,NULL,NULL,&si,&pi)){
        fprintf(stderr,"CreateProcess ffmpeg failed (%lu)\n",
                (unsigned long)GetLastError()); return -1; }
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
    g_ffmpeg_pid=(ptz_pid_t)pi.dwProcessId; c->ffmpeg_pid=g_ffmpeg_pid;
#else
    pid_t pid=fork();
    if(pid<0){ perror("fork"); return -1; }
    if(pid==0){
        if(c->rtsp_source){
            execlp(ff,ff,"-nostdin","-loglevel","warning",
                   "-rtsp_transport","tcp","-i",input,
                   "-c","copy","-f","rtsp","-rtsp_transport","tcp",
                   c->rtsp_publish,(char*)NULL);
        } else {
            execlp(ff,ff,"-nostdin","-loglevel","warning",
                   "-re","-stream_loop","-1","-i",input,
                   "-c","copy","-f","rtsp","-rtsp_transport","tcp",
                   c->rtsp_publish,(char*)NULL);
        }
        perror("exec ffmpeg"); _exit(127);
    }
    g_ffmpeg_pid=pid; c->ffmpeg_pid=pid;
#endif
    signal(SIGINT,on_signal); signal(SIGTERM,on_signal);
    fprintf(stderr,"ffmpeg RTSP relay started (pid %ld, stream copy, LAN only)\n",
            (long)g_ffmpeg_pid);
    return 0;
}
int main(int argc,char **argv){
#if defined(_WIN32)
    WSADATA wsa;
    if(WSAStartup(MAKEWORD(2,2),&wsa)!=0){
        fprintf(stderr,"WSAStartup failed\n"); return 1; }
#endif
    const char *host="127.0.0.1",*model="AW-UE80",*images="testimages";
    int port=8080;
    memset(&g_cam,0,sizeof g_cam);
    g_cam.preset_speed=180; g_cam.manual_speed=60;
    g_cam.accel=360; g_cam.jerk=3600;
    g_cam.settle_deg=0.03; g_cam.settle_time=0.35;
    g_cam.power=true; g_cam.scene=1; g_cam.af=1; g_cam.auto_iris=1;
    g_cam.shutter=0; g_cam.gain=0; g_cam.brightness=50; g_cam.detail=50;
    g_cam.pedestal=50; g_cam.colortemp=32; g_cam.tally_enable=1;
    strcpy(g_cam.title,"PTZ-EMULATOR"); strcpy(g_cam.stream_mode,"h264"); g_cam.last_preset=-1;
    g_cam.zoom=g_cam.focus=g_cam.iris=0.5;
    strcpy(g_cam.mount,"upright"); strcpy(g_cam.carrier,"static");
    g_cam.gravity_scale=1.0;
    g_cam.phys_stiff=0;    /* 0 = per-model default */
    g_cam.phys_damping=0.55;
    g_cam.carrier_speed_min=5; g_cam.carrier_speed_max=30;
    g_cam.carrier_interval=20; g_cam.carrier_move_prob=0.7;
    g_cam.carrier_accel_rate=1.2; g_cam.rng_state=1;
    for(int i=1;i<argc;i++){
        if(!strcmp(argv[i],"--host")&&i+1<argc)host=argv[++i];
        else if(!strcmp(argv[i],"--port")&&i+1<argc)port=atoi(argv[++i]);
        else if(!strcmp(argv[i],"--model")&&i+1<argc)model=argv[++i];
        else if(!strcmp(argv[i],"--config")&&i+1<argc)g_cam.config=argv[++i];
        else if(!strcmp(argv[i],"--images")&&i+1<argc)images=argv[++i];
        else if(!strcmp(argv[i],"--video")&&i+1<argc)g_cam.video_path=argv[++i];
        else if(!strcmp(argv[i],"--rtsp-publish")&&i+1<argc)g_cam.rtsp_publish=argv[++i];
        else if(!strcmp(argv[i],"--rtsp-source")&&i+1<argc)g_cam.rtsp_source=argv[++i];
        else if(!strcmp(argv[i],"--auth")&&i+1<argc)g_cam.auth=argv[++i];
        else if(!strcmp(argv[i],"--ffmpeg")&&i+1<argc)g_cam.ffmpeg_path=argv[++i];
        else if(!strcmp(argv[i],"--mount")&&i+1<argc)
            snprintf(g_cam.mount,sizeof g_cam.mount,"%s",argv[++i]);
        else if(!strcmp(argv[i],"--mount-pitch")&&i+1<argc)g_cam.mount_pitch=atof(argv[++i]);
        else if(!strcmp(argv[i],"--mount-roll")&&i+1<argc)g_cam.mount_roll=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier")&&i+1<argc){
            snprintf(g_cam.carrier,sizeof g_cam.carrier,"%s",argv[++i]);
            if(!strcmp(g_cam.carrier,"vehicle")){g_cam.sine_amp=1.5;g_cam.sine_freq=0.5;}
            else if(!strcmp(g_cam.carrier,"drone")){g_cam.sine_amp=2.5;g_cam.sine_freq=2.0;g_cam.vibration=0.02;}
            else if(!strcmp(g_cam.carrier,"ship")){g_cam.sine_amp=0.8;g_cam.sine_freq=0.1;}
        }
        else if(!strcmp(argv[i],"--carrier-accel")&&i+1<argc)g_cam.sine_amp=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-freq")&&i+1<argc)g_cam.sine_freq=atof(argv[++i]);
        else if(!strcmp(argv[i],"--gravity-scale")&&i+1<argc)g_cam.gravity_scale=atof(argv[++i]);
        else if(!strcmp(argv[i],"--stiff")&&i+1<argc){
            g_cam.phys_stiff=atof(argv[++i]);
            if(g_cam.phys_stiff<=0){
                fprintf(stderr,"--stiff must be > 0 (Nm/deg)\n"); return 2; }
        }
        else if(!strcmp(argv[i],"--damping")&&i+1<argc){
            g_cam.phys_damping=atof(argv[++i]);
            if(g_cam.phys_damping<=0||g_cam.phys_damping>2.0){
                fprintf(stderr,"--damping must be in (0, 2]\n"); return 2; }
        }
        else if(!strcmp(argv[i],"--carrier-speed-min")&&i+1<argc)g_cam.carrier_speed_min=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-speed-max")&&i+1<argc)g_cam.carrier_speed_max=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-interval-sec")&&i+1<argc)g_cam.carrier_interval=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-interval-min")&&i+1<argc)g_cam.carrier_interval_min=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-interval-max")&&i+1<argc)g_cam.carrier_interval_max=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-move-prob")&&i+1<argc)g_cam.carrier_move_prob=atof(argv[++i]);
        else if(!strcmp(argv[i],"--carrier-accel-rate")&&i+1<argc)g_cam.carrier_accel_rate=atof(argv[++i]);
        else if(!strcmp(argv[i],"--seed")&&i+1<argc)g_cam.rng_state=(uint32_t)strtoul(argv[++i],NULL,10);
        else if(!strcmp(argv[i],"--preset-speed")&&i+1<argc)g_cam.preset_speed=atof(argv[++i]);
        else if(!strcmp(argv[i],"--accel")&&i+1<argc)g_cam.accel=atof(argv[++i]);
        else if(!strcmp(argv[i],"--jerk")&&i+1<argc)g_cam.jerk=atof(argv[++i]);
        else if(!strcmp(argv[i],"--help")){
            printf("usage: ptz_emulator [--host H] [--port N] [--model AW-UE80]\n"
                   "  [--config presets.json] [--images DIR] [--video file.mp4]\n"
                   "  [--preset-speed DEG_S] [--accel A] [--jerk J]\n"
                   "  [--rtsp-publish rtsp://HOST:8554/ptz] [--rtsp-source rtsp://...]\n"
                   "  [--ffmpeg /usr/bin/ffmpeg]  (optional RTSP relay via ffmpeg)\n"
                   "  [--mount upright|ceiling|wall-north|wall-south|wall-east|wall-west|tilted]\n"
                   "  [--mount-pitch DEG] [--mount-roll DEG]\n"
                   "  [--carrier static|vehicle|drone|ship] [--carrier-accel M_S2]\n"
                   "  [--carrier-freq HZ] [--gravity-scale S]\n"
                   "  [--stiff NM_PER_DEG] [--damping ZETA]\n"
                   "  [--carrier-speed-min KMH] [--carrier-speed-max KMH]\n"
                   "  [--carrier-interval-sec S] [--carrier-interval-min S]\n"
                   "  [--carrier-interval-max S] [--carrier-move-prob 0..1]\n"
                   "  [--carrier-accel-rate M_S2] [--seed N]\n");
            return 0;
        } else {fprintf(stderr,"unknown arg: %s\n",argv[i]);return 2;}
    }
    g_cam.model=find_model(model);
    if(!g_cam.model){ fprintf(stderr,"unknown model %s\nmodels:",model);
        for(size_t i=0;i<sizeof MODELS/sizeof *MODELS;i++)
            fprintf(stderr," %s",MODELS[i].name);
        fprintf(stderr,"\n"); return 2; }
    if(g_cam.preset_speed==180) g_cam.preset_speed=g_cam.model->max_speed;
    pthread_mutex_init(&g_cam.lock,NULL);
    load_images(images); make_fallback_image();
    load_presets();
    if(strcmp(host,"127.0.0.1")&&strcmp(host,"localhost"))
        fprintf(stderr,"WARNING: binding beyond localhost; no authentication. "
                       "LAN only, never expose to the internet.\n");
#if !defined(_WIN32)
    signal(SIGPIPE,SIG_IGN);
#endif
    pthread_t mt; pthread_create(&mt,NULL,motion_thread,NULL);
    pthread_t et; pthread_create(&et,NULL,event_version_thread,NULL); pthread_detach(et);
    pthread_detach(mt);
    socket_t srv=socket(AF_INET,SOCK_STREAM,0);
    int one=1; setsockopt(srv,SOL_SOCKET,SO_REUSEADDR,(const char*)&one,sizeof one);
    struct sockaddr_in a; memset(&a,0,sizeof a); a.sin_family=AF_INET; a.sin_port=htons((uint16_t)port);
    if(!strcmp(host,"0.0.0.0"))a.sin_addr.s_addr=INADDR_ANY;
    else if(inet_pton(AF_INET,host,&a.sin_addr)!=1){
        fprintf(stderr,"bad host %s\n",host);return 2;}
    if(bind(srv,(struct sockaddr*)&a,sizeof a)||listen(srv,64)){
        fprintf(stderr,"bind/listen %s:%d: %s\n",host,port,strerror(errno));return 1;}
    if(start_ffmpeg_rtsp()!=0) return 2;
    printf("PTZ emulator %s on http://%s:%d  (Ctrl-C to stop)\n",model,host,port);
    fflush(stdout);
    for(;;){
        struct sockaddr_in pa; socklen_t pl=sizeof pa;
        socket_t fd=accept(srv,(struct sockaddr*)&pa,&pl);
        if(fd==PTZ_INVALID_SOCKET)continue;
        /* stash peer ip in a thread-local via fd table is overkill;
         * event connect uses getsockname peer through getpeername */
        pthread_t t;
        if(pthread_create(&t,NULL,conn_thread,(void*)(intptr_t)fd)==0)
            pthread_detach(t);
        else close_socket(fd);
    }
}
