// imu_bench: RK3588 MPU6050 direct I2C and legacy evdev probe.
// Direct path configures PWR_MGMT_1, DLPF (CONFIG), gyro FSR, accel +-2g and
// SMPLRT_DIV, then polls the 14-byte burst at 0x3B, deduplicating unchanged
// samples. Records who_am_i, configured range/DLPF/ODR, effective sample rate,
// jitter, static gyro bias and accel mean as one JSON document on stdout.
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
static std::string hex2(int v){char b[8];snprintf(b,sizeof b,"0x%02x",v&0xff);return b;}
static const char* ACC_MISC="/dev/mma8452_daemon";
static const char* GYR_MISC="/dev/gyrosensor";
static const unsigned GSENSOR_IOCTL_START=0x6103;
static const unsigned GSENSOR_IOCTL_CLOSE=0x6102;
static const unsigned GSENSOR_IOCTL_SET_RATE=0x40026110;
static const unsigned GYRO_IOCTL_SET_DELAY=0x40044D00;
static const unsigned GYRO_IOCTL_SET_ENABLE=0x40044D02;
static const unsigned GYRO_IOCTL_GET_DATA=0x800C4D04;
static const int DLPF_GYRO_HZ[7]={256,188,98,42,20,10,5};
static const int DLPF_ACCEL_HZ[7]={260,184,94,44,21,10,5};
static const double DLPF_DELAY_MS[7]={0.0,2.0,3.0,4.9,8.5,13.8,19.0};
static const int GYRO_RANGE_DPS[4]={250,500,1000,2000};
static const double GYRO_LSB_PER_DPS[4]={131.0,65.5,32.8,16.4};
static const double ACCEL_LSB_PER_G=16384.0;
static const uint8_t MPU_ADDR=0x68;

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
  struct i2c_msg msg; msg.addr=MPU_ADDR; msg.flags=0; msg.len=2; msg.buf=buf;
  struct i2c_rdwr_ioctl_data d; d.msgs=&msg; d.nmsgs=1;
  if(ioctl(fd,I2C_RDWR,&d)<0)return -errno; return 0;
}
static int i2c_read_regs(int fd, uint8_t reg, uint8_t* out, int n){
  struct i2c_msg msgs[2];
  msgs[0].addr=MPU_ADDR; msgs[0].flags=0; msgs[0].len=1; msgs[0].buf=&reg;
  msgs[1].addr=MPU_ADDR; msgs[1].flags=I2C_M_RD; msgs[1].len=(uint16_t)n; msgs[1].buf=out;
  struct i2c_rdwr_ioctl_data d; d.msgs=msgs; d.nmsgs=2;
  if(ioctl(fd,I2C_RDWR,&d)<0)return -errno; return 0;
}
static int i2c_read_reg(int fd, uint8_t reg, uint8_t* out){return i2c_read_regs(fd,reg,out,1);}
static int16_t be16(const uint8_t* p){return (int16_t)((p[0]<<8)|p[1]);}

struct DirectResult {
  bool ok=false; std::string error;
  int whoami=-1, pwr_mgmt1=-1, config=-1, gyro_config=-1, accel_config=-1, smplrt_div=-1;
  int fsr=0, dlpf=0, rate_div=0;
  long long polls=0, samples=0, errors=0;
  double rate_hz=0, dt_p50_ms=0, dt_p95_ms=0, dt_max_ms=0;
  std::vector<double> gx,gy,gz,ax,ay,az,temp;
};

static DirectResult run_direct(int seconds,int rate_div,int dlpf,int fsr,const char* dev){
  DirectResult r; r.fsr=fsr; r.dlpf=dlpf; r.rate_div=rate_div;
  int fd=open(dev,O_RDWR);
  if(fd<0){r.error=std::string("open ")+dev+": "+strerror(errno); return r;}
  uint8_t who=0; int e=i2c_read_reg(fd,0x75,&who);
  if(e){r.error="I2C read WHO_AM_I failed: "+std::string(strerror(-e)); close(fd); return r;}
  r.whoami=who;
  int we=0;
  we|=i2c_write_reg(fd,0x6B,0x01);              // wake, PLL with X gyro reference
  we|=i2c_write_reg(fd,0x1A,(uint8_t)(dlpf&0x07)); // DLPF_CFG
  we|=i2c_write_reg(fd,0x1B,(uint8_t)((fsr&0x03)<<3)); // GYRO_FS_SEL
  we|=i2c_write_reg(fd,0x1C,0x00);              // AFS_SEL=0, +-2g
  we|=i2c_write_reg(fd,0x19,(uint8_t)(rate_div&0xFF)); // SMPLRT_DIV
  usleep(50000);
  uint8_t rb;
  i2c_read_reg(fd,0x6B,&rb); r.pwr_mgmt1=rb;
  i2c_read_reg(fd,0x1A,&rb); r.config=rb;
  i2c_read_reg(fd,0x1B,&rb); r.gyro_config=rb;
  i2c_read_reg(fd,0x1C,&rb); r.accel_config=rb;
  i2c_read_reg(fd,0x19,&rb); r.smplrt_div=rb;
  if(we){r.error="register write failed: "+std::string(strerror(errno)); close(fd); return r;}
  const double lsb=GYRO_LSB_PER_DPS[fsr&3];
  long long t_end=now_ns()+(long long)seconds*1000000000LL;
  long long last=-1;
  uint8_t prev[14]; memset(prev,0xFF,sizeof prev);
  std::vector<double> dts;
  while(now_ns()<t_end){
    uint8_t b[14];
    if(i2c_read_regs(fd,0x3B,b,14)){r.errors++; continue;}
    r.polls++;
    if(memcmp(b,prev,sizeof b)==0)continue; // sensor has not produced a new sample yet
    memcpy(prev,b,sizeof b);
    long long t=now_ns();
    if(last>=0)dts.push_back((t-last)/1e6);
    last=t;
    r.ax.push_back(be16(b)/ACCEL_LSB_PER_G);
    r.ay.push_back(be16(b+2)/ACCEL_LSB_PER_G);
    r.az.push_back(be16(b+4)/ACCEL_LSB_PER_G);
    r.temp.push_back(be16(b+6)/340.0+36.53);
    r.gx.push_back(be16(b+8)/lsb);
    r.gy.push_back(be16(b+10)/lsb);
    r.gz.push_back(be16(b+12)/lsb);
    r.samples++;
  }
  close(fd);
  r.rate_hz=dts.empty()?0:1000.0/mean(dts);
  r.dt_p50_ms=pct(dts,0.5);
  r.dt_p95_ms=pct(dts,0.95);
  r.dt_max_ms=dts.empty()?0:*std::max_element(dts.begin(),dts.end());
  r.ok=true;
  return r;
}

int main(int argc,char** argv){
  int seconds=10, dlpf=3, fsr=1, rate_div=0; double delay_ms=-1; bool direct_only=false;
  std::string i2c_dev="/dev/i2c-3";
  for(int i=1;i<argc;i++){
    std::string a=argv[i];
    if(a=="--seconds"&&i+1<argc)seconds=atoi(argv[++i]);
    else if(a=="--delay-ms"&&i+1<argc)delay_ms=atof(argv[++i]);
    else if(a=="--direct-only")direct_only=true;
    else if(a=="--fsr"&&i+1<argc)fsr=atoi(argv[++i]);
    else if(a=="--dlpf"&&i+1<argc)dlpf=atoi(argv[++i]);
    else if(a=="--rate-div"&&i+1<argc)rate_div=atoi(argv[++i]);
    else if(a=="--i2c-dev"&&i+1<argc)i2c_dev=argv[++i];
  }
  if(fsr<0||fsr>3){fprintf(stderr,"--fsr must be 0..3\n");return 2;}
  if(dlpf<0||dlpf>6){fprintf(stderr,"--dlpf must be 0..6\n");return 2;}
  if(rate_div<0||rate_div>255){fprintf(stderr,"--rate-div must be 0..255\n");return 2;}
  if(seconds<1){fprintf(stderr,"--seconds must be >=1\n");return 2;}
  std::string out="{\n";
  out+="  \"device\": "; json_str(out,i2c_dev); out+=", \"address\": \"0x68\",\n";
  struct stat st; bool i2c_exists=stat(i2c_dev.c_str(),&st)==0;
  out+="  \"i2c_exists\": "; out+=i2c_exists?"true":"false"; out+=",\n";
  int testfd=open(i2c_dev.c_str(),O_RDWR);
  out+="  \"i2c_open_rdwr\": "; out+=(testfd>=0?"true":"false"); out+=", \"i2c_open_errno\": "; out+=std::to_string(testfd<0?errno:0); out+=", \"i2c_open_error\": "; json_str(out,testfd<0?strerror(errno):""); out+=",\n";
  if(testfd>=0)close(testfd);
  std::string drv1,drv2;
  {char buf[512]; ssize_t n=readlink("/sys/bus/i2c/devices/3-0068/driver",buf,sizeof(buf)-1); if(n>0){buf[n]=0;drv1=buf;}}
  {char buf[512]; ssize_t n=readlink("/sys/bus/i2c/devices/3-0068-1/driver",buf,sizeof(buf)-1); if(n>0){buf[n]=0;drv2=buf;}}
  out+="  \"bound_drivers\": {\"3-0068\": "; json_str(out,drv1); out+=", \"3-0068-1\": "; json_str(out,drv2); out+="},\n";
  DirectResult dr=run_direct(seconds,rate_div,dlpf,fsr,i2c_dev.c_str());
  out+="  \"direct_i2c\": {\n";
  out+="    \"ok\": "; out+=(dr.ok?"true":"false"); out+=", \"error\": "; json_str(out,dr.error); out+=",\n";
  out+="    \"who_am_i\": "; if(dr.whoami>=0)out+="\""+hex2(dr.whoami)+"\""; else out+="null";
  out+=", \"pwr_mgmt1\": "; if(dr.pwr_mgmt1>=0)out+="\""+hex2(dr.pwr_mgmt1)+"\""; else out+="null";
  out+=", \"dlpf_config\": "; if(dr.config>=0)out+="\""+hex2(dr.config)+"\""; else out+="null";
  out+=", \"dlpf_cfg\": "+std::to_string(dlpf);
  out+=", \"dlpf_gyro_hz\": "+std::to_string(DLPF_GYRO_HZ[dlpf]);
  out+=", \"dlpf_accel_hz\": "+std::to_string(DLPF_ACCEL_HZ[dlpf]);
  out+=", \"dlpf_delay_ms\": "+std::to_string(DLPF_DELAY_MS[dlpf])+",\n";
  out+="    \"gyro_config\": "; if(dr.gyro_config>=0)out+="\""+hex2(dr.gyro_config)+"\""; else out+="null";
  out+=", \"gyro_fsr_sel\": "+std::to_string(fsr);
  out+=", \"gyro_range_dps\": "+std::to_string(GYRO_RANGE_DPS[fsr]);
  out+=", \"gyro_sensitivity_lsb_per_dps\": "+std::to_string(GYRO_LSB_PER_DPS[fsr]);
  out+=", \"accel_config\": "; if(dr.accel_config>=0)out+="\""+hex2(dr.accel_config)+"\""; else out+="null";
  out+=", \"accel_range_g\": 2, \"accel_sensitivity_lsb_per_g\": "+std::to_string(ACCEL_LSB_PER_G)+",\n";
  out+="    \"sample_rate_div\": "+std::to_string(rate_div);
  out+=", \"configured_sample_rate_hz\": "+std::to_string(1000/(1+rate_div));
  out+=", \"duration_s\": "+std::to_string(seconds);
  out+=", \"polls\": "+std::to_string(dr.polls);
  out+=", \"samples\": "+std::to_string(dr.samples);
  out+=", \"errors\": "+std::to_string(dr.errors)+",\n";
  out+="    \"rate_hz\": "+std::to_string(dr.rate_hz);
  out+=", \"meets_200hz\": "; out+=(dr.ok&&dr.rate_hz>=200?"true":"false");
  out+=", \"dt_p50_ms\": "+std::to_string(dr.dt_p50_ms);
  out+=", \"dt_p95_ms\": "+std::to_string(dr.dt_p95_ms);
  out+=", \"dt_max_ms\": "+std::to_string(dr.dt_max_ms)+",\n";
  out+="    \"gyro_mean_dps\": {\"x\": "+std::to_string(mean(dr.gx))+", \"y\": "+std::to_string(mean(dr.gy))+", \"z\": "+std::to_string(mean(dr.gz))+"},";
  out+=" \"gyro_sd_dps\": {\"x\": "+std::to_string(sd(dr.gx))+", \"y\": "+std::to_string(sd(dr.gy))+", \"z\": "+std::to_string(sd(dr.gz))+"},";
  out+=" \"gyro_bias_lsb\": {\"x\": "+std::to_string(mean(dr.gx)*GYRO_LSB_PER_DPS[fsr])+", \"y\": "+std::to_string(mean(dr.gy)*GYRO_LSB_PER_DPS[fsr])+", \"z\": "+std::to_string(mean(dr.gz)*GYRO_LSB_PER_DPS[fsr])+"},\n";
  out+="    \"accel_mean_g\": {\"x\": "+std::to_string(mean(dr.ax))+", \"y\": "+std::to_string(mean(dr.ay))+", \"z\": "+std::to_string(mean(dr.az))+"},";
  out+=" \"accel_sd_g\": {\"x\": "+std::to_string(sd(dr.ax))+", \"y\": "+std::to_string(sd(dr.ay))+", \"z\": "+std::to_string(sd(dr.az))+"},";
  out+=" \"accel_norm_g\": "+std::to_string(sqrt(mean(dr.ax)*mean(dr.ax)+mean(dr.ay)*mean(dr.ay)+mean(dr.az)*mean(dr.az)))+",";
  out+=" \"temperature_c_mean\": "+std::to_string(mean(dr.temp))+"\n  }";
  if(!direct_only){
    out+=",\n";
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
    out+=", \"count\": "+std::to_string(gx.size())+", \"lsb_per_dps_assumed\": 65.5},\n";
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
