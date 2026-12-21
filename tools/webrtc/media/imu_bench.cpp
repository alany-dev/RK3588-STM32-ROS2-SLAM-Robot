// imu_bench: RK3588 MPU6050/IMU access and frequency probe.
// Measures: device permissions, kernel driver occupancy, evdev sample rate (gyro/accel),
// misc ioctl probe, static gyro/accel readings (uncalibrated), and optional direct I2C
// register access when /dev/i2c-3 is accessible (root or udev rule).
// Output: one JSON document on stdout.
#include <linux/input.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/select.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <math.h>
#include <stdint.h>
#include <string>
#include <vector>
#include <algorithm>
#include <fstream>

static long long now_ns(){struct timespec ts;clock_gettime(CLOCK_MONOTONIC,&ts);return (long long)ts.tv_sec*1000000000LL+ts.tv_nsec;}
static double pct(std::vector<double> v,double p){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[std::min(v.size()-1,(size_t)floor(p*(v.size()-1)))];}
static double mean(const std::vector<double>& v){double s=0;for(double x:v)s+=x;return v.empty()?0:s/v.size();}
static double sd(const std::vector<double>& v){if(v.empty())return 0;double m=mean(v),s=0;for(double x:v)s+=(x-m)*(x-m);return sqrt(s/v.size());}
static void json_str(std::string& out,const std::string& s){out+='"';for(char c:s){if(c=='"'||c=='\\'){out+='\\';out+=c;}else if(c=='\n')out+="\\n";else out+=c;}out+='"';}
static const char* ACC_MISC="/dev/mma8452_daemon";
static const char* GYR_MISC="/dev/gyrosensor";
static const unsigned GSENSOR_IOCTL_START=0x6103;
static const unsigned GSENSOR_IOCTL_CLOSE=0x6102;
static const unsigned GSENSOR_IOCTL_SET_RATE=0x40026110;
static const unsigned GYRO_IOCTL_SET_DELAY=0x40044D00;
static const unsigned GYRO_IOCTL_SET_ENABLE=0x40044D02;
static const unsigned GYRO_IOCTL_GET_DATA=0x800C4D04;

static std::string find_event_path(const char* name){
  for(int i=0;i<32;i++){
    char p[128]; snprintf(p,sizeof p,"/sys/class/input/event%d/device/name",i);
    std::ifstream f(p); std::string n; if(!f||!std::getline(f,n))continue;
    if(n==name){char d[64]; snprintf(d,sizeof d,"/dev/input/event%d",i); return d;}
  }
  return "";
}
static int i2c_write_reg(int fd, uint8_t reg, uint8_t val){
  uint8_t buf[2]={reg,val};
  struct i2c_msg msg; msg.addr=0x68; msg.flags=0; msg.len=2; msg.buf=buf;
  struct i2c_rdwr_ioctl_data d; d.msgs=&msg; d.nmsgs=1;
  if(ioctl(fd,I2C_RDWR,&d)<0)return -errno; return 0;
}
static int i2c_read_regs(int fd, uint8_t reg, uint8_t* out, int n){
  struct i2c_msg msgs[2];
  msgs[0].addr=0x68; msgs[0].flags=0; msgs[0].len=1; msgs[0].buf=&reg;
  msgs[1].addr=0x68; msgs[1].flags=I2C_M_RD; msgs[1].len=n; msgs[1].buf=out;
  struct i2c_rdwr_ioctl_data d; d.msgs=msgs; d.nmsgs=2;
  if(ioctl(fd,I2C_RDWR,&d)<0)return -errno; return 0;
}
static int16_t be16(const uint8_t* p){return (int16_t)((p[0]<<8)|p[1]);}

struct DirectResult { bool ok=false; std::string error; int whoami=-1; int pwr_mgmt1=-1; int gyro_config=-1; int config=-1; int smplrt_div=-1; double sample_rate_hz=0; double dt_p50_ms=0; std::vector<double> gx,gy,gz; };
static DirectResult run_direct(int seconds, int odr_div, int dlpf, int fsr){
  DirectResult r;
  int fd=open("/dev/i2c-3",O_RDWR);
  if(fd<0){r.error=std::string("open /dev/i2c-3: ")+strerror(errno); return r;}
  uint8_t who=0; int e=i2c_read_regs(fd,0x75,&who,1);
  if(e){r.error="I2C read WHO_AM_I failed: "+std::string(strerror(-e)); close(fd); return r;}
  r.whoami=who;
  uint8_t cfg=dlpf & 0x07, gc=(fsr & 0x03)<<3;
  i2c_write_reg(fd,0x6B,0x00);
  i2c_write_reg(fd,0x1A,cfg);
  i2c_write_reg(fd,0x1B,gc);
  i2c_write_reg(fd,0x19,(uint8_t)(odr_div & 0xFF));
  usleep(30000);
  uint8_t rb[5];
  i2c_read_regs(fd,0x6B,rb,1); r.pwr_mgmt1=rb[0];
  i2c_read_regs(fd,0x1A,rb,1); r.config=rb[0];
  i2c_read_regs(fd,0x1B,rb,1); r.gyro_config=rb[0];
  i2c_read_regs(fd,0x19,rb,1); r.smplrt_div=rb[0];
  long long t_end=now_ns()+(long long)seconds*1000000000LL, last=-1;
  std::vector<double> dts;
  while(now_ns()<t_end){
    uint8_t b[6]; if(i2c_read_regs(fd,0x43,b,6))continue;
    long long t=now_ns(); if(last>=0)dts.push_back((t-last)/1e6); last=t;
    r.gx.push_back(be16(b)/131.0); r.gy.push_back(be16(b+2)/131.0); r.gz.push_back(be16(b+4)/131.0);
    usleep(500);
  }
  close(fd);
  r.sample_rate_hz=dts.empty()?0:1000.0/mean(dts);
  r.dt_p50_ms=pct(dts,0.5);
  r.ok=true;
  return r;
}

int main(int argc,char** argv){
  int seconds=5; double delay_ms=-1; bool direct_only=false;
  for(int i=1;i<argc;i++){std::string a=argv[i]; if(a=="--seconds"&&i+1<argc)seconds=atoi(argv[++i]); else if(a=="--delay-ms"&&i+1<argc)delay_ms=atof(argv[++i]); else if(a=="--direct-only")direct_only=true;}
  std::string out="{\n";
  out+="  \"device\": \"/dev/i2c-3\", \"gem\": \"mpu6050@0x68\",\n";
  struct stat st; bool i2c_exists=stat("/dev/i2c-3",&st)==0;
  out+="  \"i2c_exists\": "; out+=i2c_exists?"true":"false"; out+=",\n";
  int testfd=open("/dev/i2c-3",O_RDWR);
  out+="  \"i2c_open_rdwr\": "; out+=(testfd>=0?"true":"false"); out+=", \"i2c_open_errno\": "; out+=std::to_string(testfd<0?errno:0); out+=", \"i2c_open_error\": "; json_str(out,testfd<0?strerror(errno):""); out+=",\n";
  if(testfd>=0)close(testfd);
  std::string drv1,drv2;
  {char buf[512]; ssize_t n=readlink("/sys/bus/i2c/devices/3-0068/driver",buf,sizeof(buf)-1); if(n>0){buf[n]=0;drv1=buf;}}
  {char buf[512]; ssize_t n=readlink("/sys/bus/i2c/devices/3-0068-1/driver",buf,sizeof(buf)-1); if(n>0){buf[n]=0;drv2=buf;}}
  out+="  \"bound_drivers\": {\"3-0068\": "; json_str(out,drv1); out+=", \"3-0068-1\": "; json_str(out,drv2); out+="},\n";
  DirectResult dr=run_direct(2,9,3,0);
  out+="  \"direct_i2c\": {\"ok\": "; out+=(dr.ok?"true":"false"); out+=", \"error\": "; json_str(out,dr.error); out+=", \"who_am_i\": ";
  out+=(dr.ok?std::to_string(dr.whoami):std::string("null")); out+=", \"pwr_mgmt1\": ";(dr.pwr_mgmt1>=0?out+=std::to_string(dr.pwr_mgmt1):out+="null");
  out+=", \"dlpf_config\": ";(dr.config>=0?out+=std::to_string(dr.config):out+="null");
  out+=", \"gyro_config\": ";(dr.gyro_config>=0?out+=std::to_string(dr.gyro_config):out+="null");
  out+=", \"smplrt_div\": ";(dr.smplrt_div>=0?out+=std::to_string(dr.smplrt_div):out+="null");
  out+=", \"rate_hz\": "+std::to_string(dr.sample_rate_hz)+", \"dt_p50_ms\": "+std::to_string(dr.dt_p50_ms);
  out+=", \"gx_mean_dps\": "+std::to_string(mean(dr.gx))+", \"gy_mean_dps\": "+std::to_string(mean(dr.gy))+", \"gz_mean_dps\": "+std::to_string(mean(dr.gz));
  out+=", \"gx_sd_dps\": "+std::to_string(sd(dr.gx))+", \"gy_sd_dps\": "+std::to_string(sd(dr.gy))+", \"gz_sd_dps\": "+std::to_string(sd(dr.gz))+"},\n";
  if(!direct_only){
    int am=open(ACC_MISC,O_RDWR), gm=open(GYR_MISC,O_RDWR);
    std::string accel_path=find_event_path("gsensor"), gyro_path=find_event_path("gyro");
    int r1=0,r2=0,r3=0;
    if(am>=0){int v=0;r1=ioctl(am,GSENSOR_IOCTL_START,&v);}
    if(gm>=0){int v=1;r2=ioctl(gm,GYRO_IOCTL_SET_ENABLE,&v); if(delay_ms>=0){int d=(int)delay_ms; r3=ioctl(gm,GYRO_IOCTL_SET_DELAY,&d);} }
    std::vector<long long> ts; std::vector<double> gx,gy,gz;
    int efd=-1; if(!gyro_path.empty())efd=open(gyro_path.c_str(),O_RDONLY|O_NONBLOCK|O_CLOEXEC);
    if(efd>=0){
      long long t_end=now_ns()+(long long)seconds*1000000000LL;
      struct input_event evs[64];
      while(now_ns()<t_end){
        fd_set f; FD_ZERO(&f); FD_SET(efd,&f); struct timeval tv={0,50000}; int s=select(efd+1,&f,NULL,NULL,&tv); if(s<=0)continue;
        ssize_t n=read(efd,evs,sizeof(evs)); if(n<=0)continue;
        for(size_t i=0;i<n/sizeof(evs[0]);i++){
          struct input_event& ev=evs[i];
          if(ev.type==EV_REL){ if(ev.code==3)gx.push_back(ev.value); else if(ev.code==4)gy.push_back(ev.value); else if(ev.code==5)gz.push_back(ev.value); }
          else if(ev.type==EV_SYN&&ev.code==SYN_REPORT){ ts.push_back((long long)ev.time.tv_sec*1000000000LL+ev.time.tv_usec*1000LL); }
        }
      }
      close(efd);
    }
    std::vector<double> avx,avy,avz; std::vector<long long> ats;
    int afd=-1; if(!accel_path.empty())afd=open(accel_path.c_str(),O_RDONLY|O_NONBLOCK|O_CLOEXEC);
    if(afd>=0){
      long long t_end=now_ns()+(long long)seconds*1000000000LL;
      struct input_event evs[64];
      while(now_ns()<t_end){ fd_set f; FD_ZERO(&f); FD_SET(afd,&f); struct timeval tv={0,50000}; int s=select(afd+1,&f,NULL,NULL,&tv); if(s<=0)continue; ssize_t n=read(afd,evs,sizeof(evs)); if(n<=0)continue;
        for(size_t i=0;i<n/sizeof(evs[0]);i++){ struct input_event& ev=evs[i]; if(ev.type==EV_ABS){ if(ev.code==0)avx.push_back(ev.value); else if(ev.code==1)avy.push_back(ev.value); else if(ev.code==2)avz.push_back(ev.value);} else if(ev.type==EV_SYN&&ev.code==0)ats.push_back((long long)ev.time.tv_sec*1000000000LL+ev.time.tv_usec*1000LL);} }
      close(afd);
    }
    std::vector<double> dts; for(size_t i=1;i<ts.size();i++)dts.push_back((ts[i]-ts[i-1])/1e6);
    std::vector<double> adts; for(size_t i=1;i<ats.size();i++)adts.push_back((ats[i]-ats[i-1])/1e6);
    out+="  \"evdev\": {\"misc_accel\": "; out+=(am>=0?"true":"false"); out+=", \"misc_gyro\": "; out+=(gm>=0?"true":"false");
    out+=", \"accel_event\": "; json_str(out,accel_path); out+=", \"gyro_event\": "; json_str(out,gyro_path); out+=",\n";
    out+="    \"gyro_rate_hz\": "; out+=std::to_string(dts.empty()?0:1000.0/mean(dts));
    out+=", \"gyro_samples\": "+std::to_string(ts.size())+", \"gyro_dt_p50_ms\": "+std::to_string(pct(dts,0.5))+", \"gyro_dt_p95_ms\": "+std::to_string(pct(dts,0.95));
    out+=", \"accel_rate_hz\": "+std::to_string(adts.empty()?0:1000.0/mean(adts))+", \"accel_samples\": "+std::to_string(ats.size())+",\n";
    out+="    \"gyro_raw_lsb\": {\"x_mean\": "+std::to_string(mean(gx))+", \"y_mean\": "+std::to_string(mean(gy))+", \"z_mean\": "+std::to_string(mean(gz));
    out+=", \"x_sd\": "+std::to_string(sd(gx))+", \"y_sd\": "+std::to_string(sd(gy))+", \"z_sd\": "+std::to_string(sd(gz));
    out+=", \"x_mean_dps_131\": "+std::to_string(mean(gx)/131.0)+", \"y_mean_dps_131\": "+std::to_string(mean(gy)/131.0)+", \"z_mean_dps_131\": "+std::to_string(mean(gz)/131.0)+", \"count\": "+std::to_string(gx.size())+", \"lsb_per_dps_assumed\": 131.0},\n";
    out+="    \"accel_raw_lsb\": {\"x_mean\": "+std::to_string(mean(avx))+", \"y_mean\": "+std::to_string(mean(avy))+", \"z_mean\": "+std::to_string(mean(avz));
    out+=", \"x_sd\": "+std::to_string(sd(avx))+", \"y_sd\": "+std::to_string(sd(avy))+", \"z_sd\": "+std::to_string(sd(avz))+", \"count\": "+std::to_string(avx.size())+", \"lsb_per_g_assumed\": 16384.0},\n";
    out+="    \"ioctl\": {\"start\": "+std::to_string(r1)+", \"set_enable\": "+std::to_string(r2)+", \"set_delay\": "+std::to_string(r3)+", \"get_data_0x800c4d04_errno\": ";
    { int gm2=open(GYR_MISC,O_RDWR); int err=0; if(gm2>=0){unsigned char b[16]={0}; errno=0; int r=ioctl(gm2,GYRO_IOCTL_GET_DATA,b); err=(r<0)?errno:0; close(gm2);} out+=std::to_string(err); }
    out+="}\n  }\n";
    if(am>=0)close(am); if(gm>=0)close(gm);
  }
  out+="}\n";
  printf("%s",out.c_str());
  return 0;
}
