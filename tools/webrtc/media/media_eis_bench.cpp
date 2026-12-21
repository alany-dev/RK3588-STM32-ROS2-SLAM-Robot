// media_eis_bench: V4L2 /dev/video11 NV12 DMABUF capture + GLES EIS warp benchmark for RK3588.
// Modes: capture (bypass/enabled), gpu (scenario sweep, no camera), probe (device info only).
#define EGL_EGLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 1
#include <linux/videodev2.h>
#include <linux/dma-heap.h>
#include <linux/dma-buf.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl32.h>
#include <gbm.h>
#include <libdrm/drm_fourcc.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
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
#include <vector>
#include <string>
#include <algorithm>
#include <fstream>
#include <sstream>

static long long now_ns(){struct timespec ts;clock_gettime(CLOCK_MONOTONIC,&ts);return (long long)ts.tv_sec*1000000000LL+ts.tv_nsec;}
static double pct(std::vector<double> v,double p){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[std::min(v.size()-1,(size_t)floor(p*(v.size()-1)))];}
static double mean(std::vector<double> v){double s=0;for(double x:v)s+=x;return v.empty()?0:s/v.size();}
static double sd(std::vector<double> v){if(v.empty())return 0;double m=mean(v),s=0;for(double x:v)s+=(x-m)*(x-m);return sqrt(s/v.size());}

struct Scenario { std::string name; float zoom=1.0f, roll=0.0f, rs=0.0f, k1=0.0f; };
static std::vector<Scenario> scenarios(){
  return {{"identity",1.0f,0,0,0},
          {"crop80",0.8f,0,0,0},
          {"crop80_3dof",0.8f,0.0174533f,0,0},
          {"crop80_rs",0.8f,0.0174533f,0.01f,0},
          {"crop80_distort",0.8f,0.0174533f,0.01f,-0.1f},
          {"crop80_all",0.8f,0.0174533f,0.01f,-0.1f}};
}
static Scenario find_sc(const std::string& n){for(auto&s:scenarios())if(s.name==n)return s;return scenarios()[2];}

static const char* kVert =
"#version 300 es\n"
"layout(location=0) in vec2 p;\n"
"out vec2 uv;\n"
"void main(){ uv = p*0.5+0.5; gl_Position = vec4(p,0.0,1.0); }\n";
static const char* kFrag =
"#version 300 es\n"
"precision highp float;\n"
"in vec2 uv;\n"
"out vec4 fragColor;\n"
"uniform sampler2D texY;\n"
"uniform sampler2D texUV;\n"
"uniform float zoom;\n"
"uniform float roll;\n"
"uniform float rs_k;\n"
"uniform float k1;\n"
"vec2 warp(vec2 p){\n"
"  vec2 q = p - 0.5;\n"
"  q *= zoom;\n"
"  // rolling-shutter skew: x shifted by source row (use mapped y)\n"
"  float cr = cos(roll), sr = sin(roll);\n"
"  vec2 r = vec2(cr*q.x - sr*q.y, sr*q.x + cr*q.y);\n"
"  r.x += rs_k * r.y;\n"
"  // radial lens distortion (source centered normalized, aspect-corrected)\n"
"  float r2 = dot(r, r);\n"
"  r *= (1.0 + k1 * r2);\n"
"  return r + 0.5;\n"
"}\n"
"void main(){\n"
"  vec2 sp = warp(uv);\n"
"  if(sp.x < 0.0 || sp.x > 1.0 || sp.y < 0.0 || sp.y > 1.0){ fragColor = vec4(1.0,0.0,1.0,0.0); return; }\n"
"  float y = texture(texY, sp).r;\n"
"  vec2 c = texture(texUV, sp).rg - vec2(0.5);\n"
"  float r = y + 1.402*c.y;\n"
"  float g = y - 0.344136*c.x - 0.714136*c.y;\n"
"  float b = y + 1.772*c.x;\n"
"  fragColor = vec4(clamp(r,0.0,1.0), clamp(g,0.0,1.0), clamp(b,0.0,1.0), 1.0);\n"
"}\n";

struct Gpu {
  int drm_fd=-1; EGLDisplay dpy=EGL_NO_DISPLAY; EGLContext ctx=EGL_NO_CONTEXT;
  EGLConfig cfg=nullptr; GLuint prog=0, vao=0, vbo=0, fbo=0, out_tex=0;
  int out_fd=-1; void* out_map=nullptr; size_t out_size=0; int out_w=0, out_h=0;
  int src_w=0, src_h=0, src_stride=0, src_align_h=0; int src_fd=-1; void* src_map=nullptr;
  GLuint texY=0, texUV=0;
};
static Gpu G;
typedef void (*ImgTargetFn)(GLenum, void*);
static ImgTargetFn pImgTarget = NULL;

static int dma_alloc(const char* heap, size_t len, int* fd){
  std::string path = std::string("/dev/dma_heap/") + heap;
  int h = open(path.c_str(), O_RDWR|O_CLOEXEC); if(h<0) return -1;
  struct dma_heap_allocation_data d; memset(&d,0,sizeof d);
  d.len=len; d.fd_flags=O_RDWR|O_CLOEXEC;
  int r = ioctl(h, DMA_HEAP_IOCTL_ALLOC, &d); close(h);
  if(r<0) return -1; *fd=d.fd; return 0;
}
static void dma_sync(int fd){
  if(fd<0) return;
  struct dma_buf_sync s; memset(&s,0,sizeof s);
  s.flags=DMA_BUF_SYNC_START|DMA_BUF_SYNC_RW; ioctl(fd,DMA_BUF_IOCTL_SYNC,&s);
  s.flags=DMA_BUF_SYNC_END|DMA_BUF_SYNC_RW; ioctl(fd,DMA_BUF_IOCTL_SYNC,&s);
}
static EGLImage img_y(int fd,unsigned off,unsigned pitch,unsigned w,unsigned h){
  EGLAttrib a[]={EGL_WIDTH,(EGLint)w,EGL_HEIGHT,(EGLint)h,EGL_LINUX_DRM_FOURCC_EXT,DRM_FORMAT_R8,
    EGL_DMA_BUF_PLANE0_FD_EXT,fd,EGL_DMA_BUF_PLANE0_OFFSET_EXT,(EGLint)off,EGL_DMA_BUF_PLANE0_PITCH_EXT,(EGLint)pitch,
    EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT,0,EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT,0,EGL_NONE};
  return eglCreateImage(G.dpy,EGL_NO_CONTEXT,EGL_LINUX_DMA_BUF_EXT,NULL,a);
}
static EGLImage img_uv(int fd,unsigned off,unsigned pitch,unsigned w,unsigned h){
  EGLAttrib a[]={EGL_WIDTH,(EGLint)w,EGL_HEIGHT,(EGLint)h,EGL_LINUX_DRM_FOURCC_EXT,DRM_FORMAT_GR88,
    EGL_DMA_BUF_PLANE0_FD_EXT,fd,EGL_DMA_BUF_PLANE0_OFFSET_EXT,(EGLint)off,EGL_DMA_BUF_PLANE0_PITCH_EXT,(EGLint)pitch,
    EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT,0,EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT,0,EGL_NONE};
  return eglCreateImage(G.dpy,EGL_NO_CONTEXT,EGL_LINUX_DMA_BUF_EXT,NULL,a);
}
static EGLImage img_rgba(int fd,unsigned off,unsigned pitch,unsigned w,unsigned h){
  EGLAttrib a[]={EGL_WIDTH,(EGLint)w,EGL_HEIGHT,(EGLint)h,EGL_LINUX_DRM_FOURCC_EXT,DRM_FORMAT_ABGR8888,
    EGL_DMA_BUF_PLANE0_FD_EXT,fd,EGL_DMA_BUF_PLANE0_OFFSET_EXT,(EGLint)off,EGL_DMA_BUF_PLANE0_PITCH_EXT,(EGLint)pitch,
    EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT,0,EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT,0,EGL_NONE};
  return eglCreateImage(G.dpy,EGL_NO_CONTEXT,EGL_LINUX_DMA_BUF_EXT,NULL,a);
}
static int tex_from_img(EGLImage im, GLuint* tex, bool is_target){
  if(!im){ fprintf(stderr,"eglCreateImage failed 0x%x\n",eglGetError()); return -1; }
  glGenTextures(1,tex); glBindTexture(GL_TEXTURE_2D,*tex);
  pImgTarget(GL_TEXTURE_2D, (void*)im);
  GLenum e=glGetError(); if(e){fprintf(stderr,"glEGLImageTargetTexture2DOES 0x%x\n",e);return -1;}
  if(!is_target){
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
  }
  return 0;
}
static int gpu_init(){
  G.drm_fd=open("/dev/dri/renderD128",O_RDWR|O_CLOEXEC);
  if(G.drm_fd<0){fprintf(stderr,"renderD128: %s\n",strerror(errno));return -1;}
  struct gbm_device* gbm=gbm_create_device(G.drm_fd);
  if(!gbm){fprintf(stderr,"gbm_create_device failed\n");return -1;}
  G.dpy=eglGetDisplay((EGLNativeDisplayType)gbm);
  EGLint ma,mi;
  if(!eglInitialize(G.dpy,&ma,&mi)){fprintf(stderr,"eglInitialize failed 0x%x\n",eglGetError());return -1;}
  eglBindAPI(EGL_OPENGL_ES_API);
  EGLint cfgattr[]={EGL_RENDERABLE_TYPE,EGL_OPENGL_ES3_BIT,EGL_NONE};
  EGLint n=0; eglChooseConfig(G.dpy,cfgattr,&G.cfg,1,&n);
  EGLint ca[]={EGL_CONTEXT_CLIENT_VERSION,3,EGL_NONE};
  G.ctx=eglCreateContext(G.dpy,n>0?G.cfg:EGL_NO_CONFIG_KHR,EGL_NO_CONTEXT,ca);
  if(!G.ctx){fprintf(stderr,"eglCreateContext failed 0x%x\n",eglGetError());return -1;}
  if(!eglMakeCurrent(G.dpy,EGL_NO_SURFACE,EGL_NO_SURFACE,G.ctx)){fprintf(stderr,"eglMakeCurrent failed 0x%x\n",eglGetError());return -1;}
  printf("# GL_VENDOR=%s\n# GL_RENDERER=%s\n# GL_VERSION=%s\n",glGetString(GL_VENDOR),glGetString(GL_RENDERER),glGetString(GL_VERSION));
  GLuint vs=glCreateShader(GL_VERTEX_SHADER); glShaderSource(vs,1,&kVert,NULL); glCompileShader(vs);
  GLuint fs=glCreateShader(GL_FRAGMENT_SHADER); glShaderSource(fs,1,&kFrag,NULL); glCompileShader(fs);
  pImgTarget = (ImgTargetFn)eglGetProcAddress("glEGLImageTargetTexture2DOES");
  G.prog=glCreateProgram(); glAttachShader(G.prog,vs); glAttachShader(G.prog,fs); glLinkProgram(G.prog);
  GLint ok=0; glGetProgramiv(G.prog,GL_LINK_STATUS,&ok);
  if(!ok){char log[1024];glGetProgramInfoLog(G.prog,1024,NULL,log);fprintf(stderr,"link failed: %s\n",log);return -1;}
  float quad[]={-1,-1, 1,-1, -1,1, 1,1};
  glGenVertexArrays(1,&G.vao); glBindVertexArray(G.vao);
  glGenBuffers(1,&G.vbo); glBindBuffer(GL_ARRAY_BUFFER,G.vbo);
  glBufferData(GL_ARRAY_BUFFER,sizeof(quad),quad,GL_STATIC_DRAW);
  glEnableVertexAttribArray(0); glVertexAttribPointer(0,2,GL_FLOAT,GL_FALSE,0,NULL);
  return 0;
}
static int gpu_config_src(int w,int h){
  G.src_w=w; G.src_h=h; G.src_stride=w; G.src_align_h=(h+15)&~15;
  size_t ysz=(size_t)G.src_stride*G.src_align_h;
  G.src_fd=-1;
  if(dma_alloc("cma",ysz*3/2,&G.src_fd)){fprintf(stderr,"dma alloc src failed\n");return -1;}
  G.src_map=mmap(NULL,ysz*3/2,PROT_READ|PROT_WRITE,MAP_SHARED,G.src_fd,0);
  if(G.src_map==MAP_FAILED){fprintf(stderr,"mmap src failed\n");return -1;}
  memset(G.src_map,128,ysz*3/2);
  EGLImage iy=img_y(G.src_fd,0,G.src_stride,w,h);
  EGLImage iuv=img_uv(G.src_fd,(unsigned)ysz,G.src_stride,w/2,h/2);
  if(tex_from_img(iy,&G.texY,false)||tex_from_img(iuv,&G.texUV,false))return -1;
  return 0;
}
static int gpu_config_out(int w,int h){
  G.out_w=w; G.out_h=h; G.out_size=(size_t)w*h*4; G.out_fd=-1;
  if(dma_alloc("cma",G.out_size,&G.out_fd)){fprintf(stderr,"dma alloc out failed\n");return -1;}
  G.out_map=mmap(NULL,G.out_size,PROT_READ|PROT_WRITE,MAP_SHARED,G.out_fd,0);
  if(G.out_map==MAP_FAILED){fprintf(stderr,"mmap out failed\n");return -1;}
  memset(G.out_map,0,G.out_size);
  dma_sync(G.out_fd);
  EGLImage im=img_rgba(G.out_fd,0,(unsigned)w*4,w,h);
  if(tex_from_img(im,&G.out_tex,true))return -1;
  glGenFramebuffers(1,&G.fbo); glBindFramebuffer(GL_FRAMEBUFFER,G.fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,G.out_tex,0);
  GLenum dbuf = GL_COLOR_ATTACHMENT0; glDrawBuffers(1, &dbuf);
  GLenum st=glCheckFramebufferStatus(GL_FRAMEBUFFER);
  if(st!=GL_FRAMEBUFFER_COMPLETE){fprintf(stderr,"FBO incomplete 0x%x\n",st);return -1;}
  return 0;
}
static void gpu_draw(const Scenario& sc,int src_y_tex,int src_uv_tex){
  glBindFramebuffer(GL_FRAMEBUFFER,G.fbo);
  glViewport(0,0,G.out_w,G.out_h);
  glUseProgram(G.prog);
  glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D,src_y_tex);
  glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D,src_uv_tex);
  glUniform1i(glGetUniformLocation(G.prog,"texY"),0);
  glUniform1i(glGetUniformLocation(G.prog,"texUV"),1);
  glUniform1f(glGetUniformLocation(G.prog,"zoom"),sc.zoom);
  glUniform1f(glGetUniformLocation(G.prog,"roll"),sc.roll);
  glUniform1f(glGetUniformLocation(G.prog,"rs_k"),sc.rs);
  glUniform1f(glGetUniformLocation(G.prog,"k1"),sc.k1);
  glBindVertexArray(G.vao);
  glDrawArrays(GL_TRIANGLE_STRIP,0,4);
}
static long long gpu_check_alpha(size_t* nonopaque, size_t* total){
  glFinish();
  dma_sync(G.out_fd);
  size_t t=(size_t)G.out_w*G.out_h;
  std::vector<unsigned char> px(t*4);
  glReadPixels(0,0,G.out_w,G.out_h,GL_RGBA,GL_UNSIGNED_BYTE,px.data());
  size_t np=0;
  for(size_t i=0;i<t;i++){ if(px[i*4+3]!=255) np++; }
  if(nonopaque)*nonopaque=np; if(total)*total=t; return (long long)np;
}

struct V4L2Cap {
  int fd=-1; int width=0,height=0,stride=0,align_h=0,nbuf=0;
  int fds[8]; void* maps[8]; GLuint texY[8], texUV[8]; size_t len=0;
  bool streaming=false;
};
static V4L2Cap V;

static int v4l2_init(int w,int h,int nbuf){
  memset(&V,0,sizeof V); V.fd=open("/dev/video11",O_RDWR|O_NONBLOCK|O_CLOEXEC);
  if(V.fd<0){fprintf(stderr,"video11: %s\n",strerror(errno));return -1;}
  struct v4l2_capability cap; memset(&cap,0,sizeof cap);
  if(ioctl(V.fd,VIDIOC_QUERYCAP,&cap)<0){fprintf(stderr,"QUERYCAP: %s\n",strerror(errno));return -1;}
  printf("# cap driver=%s card=%s caps=0x%x video_caps=0x%x\n",cap.driver,cap.card,cap.capabilities,cap.device_caps);
  struct v4l2_format fmt; memset(&fmt,0,sizeof fmt);
  fmt.type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  fmt.fmt.pix_mp.width=w; fmt.fmt.pix_mp.height=h;
  fmt.fmt.pix_mp.pixelformat=V4L2_PIX_FMT_NV12; fmt.fmt.pix_mp.field=V4L2_FIELD_NONE;
  fmt.fmt.pix_mp.num_planes=1;
  if(ioctl(V.fd,VIDIOC_S_FMT,&fmt)<0){fprintf(stderr,"S_FMT: %s\n",strerror(errno));return -1;}
  V.width=fmt.fmt.pix_mp.width; V.height=fmt.fmt.pix_mp.height;
  V.stride=fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
  unsigned sizeimage=fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
  V.align_h=(V.height+15)&~15;
  V.len=(size_t)V.stride*V.align_h*3/2;
  printf("# fmt %dx%d fourcc=%c%c%c%c stride=%d sizeimage=%u (driver) need=%zu aligned_h=%d\n",
    V.width,V.height,fmt.fmt.pix_mp.pixelformat&255,(fmt.fmt.pix_mp.pixelformat>>8)&255,(fmt.fmt.pix_mp.pixelformat>>16)&255,(fmt.fmt.pix_mp.pixelformat>>24)&255,
    V.stride,sizeimage,V.len,V.align_h);
  struct v4l2_requestbuffers rb; memset(&rb,0,sizeof rb);
  rb.count=nbuf; rb.type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; rb.memory=V4L2_MEMORY_DMABUF;
  if(ioctl(V.fd,VIDIOC_REQBUFS,&rb)<0){fprintf(stderr,"REQBUFS: %s\n",strerror(errno));return -1;}
  V.nbuf=rb.count;
  for(int i=0;i<V.nbuf;i++){
    if(dma_alloc("cma",V.len,&V.fds[i])){fprintf(stderr,"dma alloc buf %d failed\n",i);return -1;}
    V.maps[i]=mmap(NULL,V.len,PROT_READ|PROT_WRITE,MAP_SHARED,V.fds[i],0);
    if(V.maps[i]==MAP_FAILED){fprintf(stderr,"mmap buf %d failed\n",i);return -1;}
    struct v4l2_buffer b; struct v4l2_plane pl; memset(&b,0,sizeof b); memset(&pl,0,sizeof pl);
    b.type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; b.memory=V4L2_MEMORY_DMABUF; b.index=i;
    b.m.planes=&pl; b.length=1; pl.length=V.len; pl.m.fd=V.fds[i];
    if(ioctl(V.fd,VIDIOC_QBUF,&b)<0){fprintf(stderr,"QBUF %d: %s\n",i,strerror(errno));return -1;}
    EGLImage iy=img_y(V.fds[i],0,(unsigned)V.stride,V.width,V.height);
    EGLImage iuv=img_uv(V.fds[i],(unsigned)V.stride*V.align_h,(unsigned)V.stride,V.width/2,V.height/2);
    if(tex_from_img(iy,&V.texY[i],false)||tex_from_img(iuv,&V.texUV[i],false))return -1;
  }
  printf("# buffers=%d\n",V.nbuf);
  int type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  if(ioctl(V.fd,VIDIOC_STREAMON,&type)<0){fprintf(stderr,"STREAMON: %s\n",strerror(errno));return -1;}
  V.streaming=true;
  return 0;
}
static void v4l2_close(){
  if(V.streaming){int type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; ioctl(V.fd,VIDIOC_STREAMOFF,&type);V.streaming=false;}
  if(V.fd>=0){close(V.fd); V.fd=-1;}
}

struct Stats {
  long long device_frames=0, delivered_frames=0, dropped_paced=0, dq_errs=0, timeouts=0;
  std::vector<double> dt_ms, lat_ms, gpu_ms;
  double duration_s=0;
};

static int run_capture(int w,int h,int cap_fps,int seconds,bool eis,const Scenario& sc,const char* json_path,const char* label){
  if(gpu_init())return 1;
  if(gpu_config_out((int)(w*0.8),(int)(h*0.8)))return 1;
  if(v4l2_init(w,h,4))return 1;
  long long period_ns=(long long)(1e9/cap_fps);
  long long t_start=now_ns(), t_end=t_start+(long long)seconds*1000000000LL;
  long long last_accept=t_start-period_ns;
  long long last_ts=-1;
  Stats st;
  size_t nonopaque=0,total=0;
  bool checked=false;
  while(now_ns()<t_end){
    fd_set f; FD_ZERO(&f); FD_SET(V.fd,&f);
    struct timeval tv={0,20000};
    int r=select(V.fd+1,&f,NULL,NULL,&tv);
    if(r<=0){st.timeouts++;continue;}
    struct v4l2_buffer b; struct v4l2_plane pl; memset(&b,0,sizeof b); memset(&pl,0,sizeof pl);
    b.type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; b.memory=V4L2_MEMORY_DMABUF; b.m.planes=&pl; b.length=1;
    if(ioctl(V.fd,VIDIOC_DQBUF,&b)<0){ if(errno==EAGAIN)continue; st.dq_errs++; if(st.dq_errs<5)fprintf(stderr,"DQBUF: %s\n",strerror(errno)); break; }
    long long dq=now_ns();
    long long ts=(long long)b.timestamp.tv_sec*1000000000LL+(long long)b.timestamp.tv_usec*1000LL;
    st.device_frames++;
    bool accept = (dq-last_accept)>=period_ns-2000000LL;
    if(!accept){st.dropped_paced++; ioctl(V.fd,VIDIOC_QBUF,&b); continue;}
    last_accept=dq;
    st.delivered_frames++;
    if(last_ts>=0) st.dt_ms.push_back((ts-last_ts)/1e6);
    last_ts=ts;
    double lat=(dq-ts)/1e6; if(lat<200) st.lat_ms.push_back(lat);
    if(eis){
      long long g0=now_ns();
      gpu_draw(sc,(int)V.texY[b.index],(int)V.texUV[b.index]);
      glFinish();
      long long g1=now_ns();
      st.gpu_ms.push_back((g1-g0)/1e6);
      if(!checked && st.delivered_frames>=5){ gpu_check_alpha(&nonopaque,&total); checked=true; }
    }
    ioctl(V.fd,VIDIOC_QBUF,&b);
  }
  st.duration_s=(now_ns()-t_start)/1e9;
  double dev_fps=st.device_frames/st.duration_s, del_fps=st.delivered_frames/st.duration_s;
  double boundary_pct= total? 100.0*nonopaque/total : 0.0;
  printf("# label=%s mode=%s w=%d h=%d dst=%dx%d device_fps=%.2f delivered_fps=%.2f dropped=%lld dq_errs=%lld timeouts=%lld\n",
    label, eis?"enabled":"bypass", w,h,G.out_w,G.out_h,dev_fps,del_fps,st.dropped_paced,st.dq_errs,st.timeouts);
  printf("# dt_ms p50=%.3f p95=%.3f max=%.3f lat_ms p50=%.2f p95=%.2f\n",pct(st.dt_ms,0.5),pct(st.dt_ms,0.95),pct(st.dt_ms,1.0),pct(st.lat_ms,0.5),pct(st.lat_ms,0.95));
  if(eis) printf("# gpu_ms p50=%.3f p95=%.3f max=%.3f mean=%.3f nonopaque_out_pct=%.3f\n",pct(st.gpu_ms,0.5),pct(st.gpu_ms,0.95),pct(st.gpu_ms,1.0),mean(st.gpu_ms),boundary_pct);
  if(json_path){
    std::ofstream f(json_path);
    f << "{\n";
    f << "  \"label\": \"" << label << "\",\n";
    f << "  \"mode\": \"" << (eis?"enabled":"bypass") << "\",\n";
    f << "  \"width\": " << w << ", \"height\": " << h << ", \"out_width\": " << G.out_w << ", \"out_height\": " << G.out_h << ",\n";
    f << "  \"device\": \"/dev/video11\", \"fourcc\": \"NV12\", \"memory\": \"DMABUF\", \"dma_heap\": \"cma\", \"buffers\": " << V.nbuf << ",\n";
    f << "  \"stride\": " << V.stride << ", \"driver_sizeimage\": " << ((size_t)V.stride*V.height*3/2) << ", \"aligned_h\": " << V.align_h << ", \"buffer_bytes\": " << V.len << ",\n";
    f << "  \"duration_s\": " << st.duration_s << ", \"device_frames\": " << st.device_frames << ", \"delivered_frames\": " << st.delivered_frames << ", \"dropped_paced\": " << st.dropped_paced << ", \"dq_errs\": " << st.dq_errs << ", \"timeouts\": " << st.timeouts << ",\n";
    f << "  \"device_fps\": " << dev_fps << ", \"delivered_fps\": " << del_fps << ",\n";
    f << "  \"dt_ms\": {\"p50\": " << pct(st.dt_ms,0.5) << ", \"p95\": " << pct(st.dt_ms,0.95) << ", \"max\": " << pct(st.dt_ms,1.0) << "},\n";
    f << "  \"lat_ms\": {\"p50\": " << pct(st.lat_ms,0.5) << ", \"p95\": " << pct(st.lat_ms,0.95) << "},\n";
    f << "  \"scenario\": \"" << sc.name << "\", \"zoom\": " << sc.zoom << ", \"roll_rad\": " << sc.roll << ", \"rs_k\": " << sc.rs << ", \"k1\": " << sc.k1 << ",\n";
    f << "  \"gpu_ms\": {\"p50\": " << pct(st.gpu_ms,0.5) << ", \"p95\": " << pct(st.gpu_ms,0.95) << ", \"max\": " << pct(st.gpu_ms,1.0) << ", \"mean\": " << mean(st.gpu_ms) << "},\n";
    f << "  \"nonopaque_out_pct\": " << boundary_pct << "\n";
    f << "}\n";
  }
  v4l2_close();
  return 0;
}

static int run_gpu_sweep(int w,int h,int frames,const char* json_path,const char* label){
  if(gpu_init())return 1;
  if(gpu_config_src(w,h))return 1;
  if(gpu_config_out((int)(w*0.8),(int)(h*0.8)))return 1;
  std::ofstream jf;
  if(json_path){jf.open(json_path); jf << "{\n  \"label\": \"" << label << "\", \"width\": " << w << ", \"height\": " << h << ", \"out_width\": " << G.out_w << ", \"out_height\": " << G.out_h << ", \"frames\": " << frames << ", \"scenarios\": {\n";}
  bool first=true;
  for(auto& sc:scenarios()){
    // warmup
    for(int i=0;i<10;i++){gpu_draw(sc,(int)G.texY,(int)G.texUV);}
    glFinish();
    size_t np=0,t=0; gpu_check_alpha(&np,&t);
    std::vector<double> ms; ms.reserve(frames);
    long long t0=now_ns();
    for(int i=0;i<frames;i++){
      long long g0=now_ns();
      gpu_draw(sc,(int)G.texY,(int)G.texUV);
      glFinish();
      long long g1=now_ns();
      ms.push_back((g1-g0)/1e6);
    }
    double total_ms=(now_ns()-t0)/1e6;
    double boundary_pct=t?100.0*np/t:0.0;
    printf("# gpu scenario=%s frames=%d p50=%.4f p95=%.4f max=%.4f mean=%.4f total_fps=%.1f nonopaque_out_pct=%.3f\n",
      sc.name.c_str(),frames,pct(ms,0.5),pct(ms,0.95),pct(ms,1.0),mean(ms),frames/(total_ms/1000.0),boundary_pct);
    if(json_path){
      if(!first)jf << ",\n";
      first=false;
      jf << "    \"" << sc.name << "\": {\"zoom\": " << sc.zoom << ", \"roll_rad\": " << sc.roll << ", \"rs_k\": " << sc.rs << ", \"k1\": " << sc.k1 << ", \"gpu_ms\": {\"p50\": " << pct(ms,0.5) << ", \"p95\": " << pct(ms,0.95) << ", \"max\": " << pct(ms,1.0) << ", \"mean\": " << mean(ms) << "}, \"nonopaque_out_pct\": " << boundary_pct << "}";
    }
  }
  if(json_path){jf << "\n  }\n}\n";}
  return 0;
}
static const char* devname(const std::string& path){static std::string n; n=""; std::ifstream f(path+"/device/name"); if(f)std::getline(f,n); return n.c_str();}
static int run_probe(){
  printf("## probe: devices\n");
  for(const char* p:{"/dev/video11","/dev/i2c-3","/dev/gyrosensor","/dev/mma8452_daemon","/dev/dri/renderD128","/dev/rga","/dev/mpp_service"}){
    struct stat st; int r=stat(p,&st);
    printf("%s: %s mode=%o\n",p,r?"MISSING":"ok",r?0:st.st_mode);
  }
  for(const char* p:{"/sys/bus/i2c/devices/3-0068/driver","/sys/bus/i2c/devices/3-0068-1/driver"}){
    char buf[512]; ssize_t n=readlink(p,buf,sizeof(buf)-1); if(n>0){buf[n]=0;printf("%s -> %s\n",p,buf);}else printf("%s -> (none)\n",p);
  }
  int fd=open("/dev/i2c-3",O_RDWR);
  printf("open(/dev/i2c-3,O_RDWR) = %d errno=%d (%s)\n",fd,fd<0?errno:0,fd<0?strerror(errno):"ok"); if(fd>=0)close(fd);
  for(int i=0;i<8;i++){ char p[128]; snprintf(p,sizeof p,"/sys/class/input/event%d",i); std::string nm=devname(p); if(!nm.empty())printf("input event%d: %s\n",i,nm.c_str()); }
  return 0;
}
int main(int argc,char** argv){
  std::string mode="capture", scen="crop80_3dof", json, label="bench";
  int w=1920,h=1080,fps=30,seconds=5,frames=200;
  bool eis=true;
  for(int i=1;i<argc;i++){
    std::string a=argv[i];
    if(a=="--mode"&&i+1<argc)mode=argv[++i];
    else if(a=="--scenario"&&i+1<argc)scen=argv[++i];
    else if(a=="--json"&&i+1<argc)json=argv[++i];
    else if(a=="--label"&&i+1<argc)label=argv[++i];
    else if(a=="--width"&&i+1<argc)w=atoi(argv[++i]);
    else if(a=="--height"&&i+1<argc)h=atoi(argv[++i]);
    else if(a=="--fps"&&i+1<argc)fps=atoi(argv[++i]);
    else if(a=="--seconds"&&i+1<argc)seconds=atoi(argv[++i]);
    else if(a=="--frames"&&i+1<argc)frames=atoi(argv[++i]);
    else if(a=="--bypass")eis=false;
    else if(a=="--probe")mode="probe";
  }
  if(mode=="probe")return run_probe();
  if(mode=="gpu")return run_gpu_sweep(w,h,frames,json.empty()?nullptr:json.c_str(),label.c_str());
  Scenario sc=find_sc(scen);
  return run_capture(w,h,fps,seconds,eis,sc,json.empty()?nullptr:json.c_str(),label.c_str());
}
