// Copyright 2026 alany-dev
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include "robot_webrtc/av/eis/eis_warp_backend.hpp"

#include <cmath>
#include <cstring>
#include <utility>

#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_EIS_GPU
#define EGL_EGLEXT_PROTOTYPES 1
#define GL_GLEXT_PROTOTYPES 1
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl32.h>
#include <gbm.h>
#include <libdrm/drm_fourcc.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>

#include <fcntl.h>
#include <unistd.h>

#include <unordered_map>
#include <vector>
#endif

namespace robot_webrtc::av
{
#if ROBOT_WEBRTC_HAVE_EIS_GPU
namespace
{
void dmabuf_sync(int fd, uint64_t flags)
{
  if (fd < 0) {
    return;
  }
  struct dma_buf_sync sync;
  std::memset(&sync, 0, sizeof(sync));
  sync.flags = flags;
  ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
}

GLuint compile_shader(GLenum type, const char * source, std::string & error)
{
  const GLuint shader = glCreateShader(type);
  glShaderSource(shader, 1, &source, nullptr);
  glCompileShader(shader);
  GLint compiled = 0;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
  if (!compiled) {
    char log[1024] = {};
    glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
    error = std::string("shader compile failed: ") + log;
    glDeleteShader(shader);
    return 0;
  }
  return shader;
}

GLuint link_program(
  const char * vertex_source, const char * fragment_source, std::string & error)
{
  const GLuint vertex = compile_shader(GL_VERTEX_SHADER, vertex_source, error);
  if (vertex == 0) {
    return 0;
  }
  const GLuint fragment = compile_shader(GL_FRAGMENT_SHADER, fragment_source, error);
  if (fragment == 0) {
    glDeleteShader(vertex);
    return 0;
  }
  const GLuint program = glCreateProgram();
  glAttachShader(program, vertex);
  glAttachShader(program, fragment);
  glLinkProgram(program);
  glDeleteShader(vertex);
  glDeleteShader(fragment);
  GLint linked = 0;
  glGetProgramiv(program, GL_LINK_STATUS, &linked);
  if (!linked) {
    char log[1024] = {};
    glGetProgramInfoLog(program, sizeof(log), nullptr, log);
    error = std::string("program link failed: ") + log;
    glDeleteProgram(program);
    return 0;
  }
  return program;
}

const char * kVertexShader =
  "#version 300 es\n"
  "layout(location=0) in vec2 p;\n"
  "out vec2 uv;\n"
  "void main(){ uv = p * 0.5 + 0.5; gl_Position = vec4(p, 0.0, 1.0); }\n";

const char * kWarpShader =
  "#version 300 es\n"
  "precision highp float;\n"
  "in vec2 uv;\n"
  "out vec4 fragColor;\n"
  "uniform sampler2D texY;\n"
  "uniform sampler2D texUV;\n"
  "uniform mat3 rowM[16];\n"
  "uniform int warpRows;\n"
  "uniform float fx, fy, cx, cy;\n"
  "uniform float k1, k2, p1, p2, k3;\n"
  "uniform vec2 srcSize;\n"
  "uniform vec2 outSize;\n"
  "void main(){\n"
  "  vec2 pix = uv * outSize;\n"
  "  int i0 = 0; float f = 0.0;\n"
  "  if (warpRows > 1) {\n"
  "    float g = clamp(uv.y * float(warpRows - 1), 0.0, float(warpRows - 1));\n"
  "    i0 = min(int(floor(g)), warpRows - 2);\n"
  "    f = fract(g);\n"
  "  }\n"
  "  mat3 M = rowM[i0];\n"
  "  if (warpRows > 1) { M = rowM[i0] * (1.0 - f) + rowM[i0 + 1] * f; }\n"
  "  vec3 ray = M * vec3(pix, 1.0);\n"
  "  if (abs(ray.z) < 1e-9) { fragColor = vec4(0.0, 0.0, 0.0, 1.0); return; }\n"
  "  vec2 x = ray.xy / ray.z;\n"
  "  float r2 = dot(x, x);\n"
  "  float r4 = r2 * r2;\n"
  "  float r6 = r4 * r2;\n"
  "  float radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;\n"
  "  vec2 xd;\n"
  "  xd.x = x.x * radial + 2.0 * p1 * x.x * x.y + p2 * (r2 + 2.0 * x.x * x.x);\n"
  "  xd.y = x.y * radial + p1 * (r2 + 2.0 * x.y * x.y) + 2.0 * p2 * x.x * x.y;\n"
  "  vec2 srcPix = vec2(fx * xd.x + cx, fy * xd.y + cy);\n"
  "  vec2 st = vec2(srcPix.x / srcSize.x, srcPix.y / srcSize.y);\n"
  "  if (st.x < 0.0 || st.x > 1.0 || st.y < 0.0 || st.y > 1.0) {\n"
  "    fragColor = vec4(0.0, 0.0, 0.0, 1.0); return;\n"
  "  }\n"
  "  float y = texture(texY, st).r;\n"
  "  vec2 c = texture(texUV, st).rg - vec2(0.5);\n"
  "  float r = y + 1.402 * c.y;\n"
  "  float g = y - 0.344136 * c.x - 0.714136 * c.y;\n"
  "  float b = y + 1.772 * c.x;\n"
  "  fragColor = vec4(clamp(r, 0.0, 1.0), clamp(g, 0.0, 1.0), clamp(b, 0.0, 1.0), 1.0);\n"
  "}\n";

const char * kYShader =
  "#version 300 es\n"
  "precision highp float;\n"
  "in vec2 uv;\n"
  "out vec4 fragColor;\n"
  "uniform sampler2D texRGBA;\n"
  "void main(){\n"
  "  vec3 c = texture(texRGBA, uv).rgb;\n"
  "  float y = 0.299 * c.r + 0.587 * c.g + 0.114 * c.b;\n"
  "  fragColor = vec4(clamp(y, 0.0, 1.0), 0.0, 0.0, 1.0);\n"
  "}\n";

const char * kUVShader =
  "#version 300 es\n"
  "precision highp float;\n"
  "in vec2 uv;\n"
  "out vec4 fragColor;\n"
  "uniform sampler2D texRGBA;\n"
  "void main(){\n"
  "  vec3 c = texture(texRGBA, uv).rgb;\n"
  "  float u = -0.168736 * c.r - 0.331264 * c.g + 0.5 * c.b + 0.5;\n"
  "  float v = 0.5 * c.r - 0.418688 * c.g - 0.081312 * c.b + 0.5;\n"
  "  fragColor = vec4(clamp(u, 0.0, 1.0), clamp(v, 0.0, 1.0), 0.0, 1.0);\n"
  "}\n";

EGLImage create_dmabuf_image(
  EGLDisplay display, int fd, uint32_t fourcc, uint32_t offset, uint32_t pitch,
  uint32_t width, uint32_t height)
{
  const EGLAttrib attributes[] = {
    EGL_WIDTH, static_cast<EGLint>(width),
    EGL_HEIGHT, static_cast<EGLint>(height),
    EGL_LINUX_DRM_FOURCC_EXT, static_cast<EGLint>(fourcc),
    EGL_DMA_BUF_PLANE0_FD_EXT, static_cast<EGLint>(fd),
    EGL_DMA_BUF_PLANE0_OFFSET_EXT, static_cast<EGLint>(offset),
    EGL_DMA_BUF_PLANE0_PITCH_EXT, static_cast<EGLint>(pitch),
    EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT, 0,
    EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT, 0,
    EGL_NONE};
  return eglCreateImage(
    display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attributes);
}

bool attach_texture(GLenum target, GLuint texture, EGLImage image, bool render_target)
{
  using ImageTargetFn = void (*)(GLenum, void *);
  const auto target_fn = reinterpret_cast<ImageTargetFn>(
    eglGetProcAddress("glEGLImageTargetTexture2DOES"));
  if (target_fn == nullptr) {
    return false;
  }
  glBindTexture(target, texture);
  target_fn(target, reinterpret_cast<void *>(image));
  if (glGetError() != GL_NO_ERROR) {
    return false;
  }
  if (render_target) {
    glTexParameteri(target, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(target, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(target, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(target, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  } else {
    glTexParameteri(target, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(target, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(target, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(target, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  }
  return true;
}

}  // namespace

class GpuEisWarpBackend : public WarpBackend
{
public:
  explicit GpuEisWarpBackend(std::string device)
  : device_(std::move(device))
  {
  }

  ~GpuEisWarpBackend() override
  {
    shutdown();
  }

  const char * name() const override {return "gles";}

  bool init(std::string & error) override
  {
    if (initialized_) {
      return true;
    }
    drm_fd_ = ::open(device_.c_str(), O_RDWR | O_CLOEXEC);
    if (drm_fd_ < 0) {
      error = "cannot open GPU device " + device_;
      return false;
    }
    gbm_ = gbm_create_device(drm_fd_);
    if (gbm_ == nullptr) {
      error = "gbm_create_device failed";
      shutdown();
      return false;
    }
    display_ = eglGetDisplay(static_cast<EGLNativeDisplayType>(gbm_));
    if (display_ == EGL_NO_DISPLAY) {
      error = "eglGetDisplay failed";
      shutdown();
      return false;
    }
    EGLint major = 0;
    EGLint minor = 0;
    if (!eglInitialize(display_, &major, &minor)) {
      error = "eglInitialize failed";
      shutdown();
      return false;
    }
    if (!eglBindAPI(EGL_OPENGL_ES_API)) {
      error = "eglBindAPI failed";
      shutdown();
      return false;
    }
    const EGLint config_attributes[] = {
      EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_NONE};
    EGLint config_count = 0;
    eglChooseConfig(display_, config_attributes, &config_, 1, &config_count);
    const EGLint context_attributes[] = {
      EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    context_ = eglCreateContext(
      display_, config_count > 0 ? config_ : EGL_NO_CONFIG_KHR,
      EGL_NO_CONTEXT, context_attributes);
    if (context_ == EGL_NO_CONTEXT) {
      error = "eglCreateContext failed";
      shutdown();
      return false;
    }
    if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_)) {
      error = "eglMakeCurrent failed";
      shutdown();
      return false;
    }
    warp_program_ = link_program(kVertexShader, kWarpShader, error);
    if (warp_program_ == 0) {
      shutdown();
      return false;
    }
    y_program_ = link_program(kVertexShader, kYShader, error);
    if (y_program_ == 0) {
      shutdown();
      return false;
    }
    uv_program_ = link_program(kVertexShader, kUVShader, error);
    if (uv_program_ == 0) {
      shutdown();
      return false;
    }
    const float quad[] = {-1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, 1.0f, 1.0f};
    glGenVertexArrays(1, &vao_);
    glBindVertexArray(vao_);
    glGenBuffers(1, &vbo_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr);
    initialized_ = true;
    return true;
  }

  void shutdown() override
  {
    if (display_ != EGL_NO_DISPLAY && context_ != EGL_NO_CONTEXT) {
      eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_);
    }
    for (auto & entry : input_cache_) {
      destroy_input(entry.second);
    }
    input_cache_.clear();
    for (auto & entry : output_cache_) {
      destroy_output(entry.second);
    }
    output_cache_.clear();
    if (rgba_texture_ != 0) {
      glDeleteTextures(1, &rgba_texture_);
      rgba_texture_ = 0;
    }
    if (rgba_fbo_ != 0) {
      glDeleteFramebuffers(1, &rgba_fbo_);
      rgba_fbo_ = 0;
    }
    if (warp_program_ != 0) {
      glDeleteProgram(warp_program_);
      warp_program_ = 0;
    }
    if (y_program_ != 0) {
      glDeleteProgram(y_program_);
      y_program_ = 0;
    }
    if (uv_program_ != 0) {
      glDeleteProgram(uv_program_);
      uv_program_ = 0;
    }
    if (vbo_ != 0) {
      glDeleteBuffers(1, &vbo_);
      vbo_ = 0;
    }
    if (vao_ != 0) {
      glDeleteVertexArrays(1, &vao_);
      vao_ = 0;
    }
    if (display_ != EGL_NO_DISPLAY) {
      if (context_ != EGL_NO_CONTEXT) {
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        eglDestroyContext(display_, context_);
        context_ = EGL_NO_CONTEXT;
      }
      eglTerminate(display_);
      display_ = EGL_NO_DISPLAY;
    }
    if (gbm_ != nullptr) {
      gbm_device_destroy(gbm_);
      gbm_ = nullptr;
    }
    if (drm_fd_ >= 0) {
      ::close(drm_fd_);
      drm_fd_ = -1;
    }
    initialized_ = false;
  }

  bool warp(const EisWarpRequest & request, std::string & error) override
  {
    if (!initialized_) {
      error = "GPU backend not initialized";
      return false;
    }
    const FrameMeta & input_meta = request.input.meta();
    const EisWarpParams & params = request.params;
    if (input_meta.width != params.source_width ||
      input_meta.height != params.source_height)
    {
      error = "input metadata does not match warp parameters";
      return false;
    }
    if (!ensure_rgba_target(
        params.output_width, params.output_height, error))
    {
      return false;
    }
    InputTexture * input_texture = ensure_input_texture(
      request.input, params, error);
    if (input_texture == nullptr) {
      return false;
    }
    OutputTarget * output_target = ensure_output_target(
      request.output, params, error);
    if (output_target == nullptr) {
      return false;
    }

    glBindFramebuffer(GL_FRAMEBUFFER, rgba_fbo_);
    glViewport(0, 0, params.output_width, params.output_height);
    glUseProgram(warp_program_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, input_texture->y);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, input_texture->uv);
    glUniform1i(glGetUniformLocation(warp_program_, "texY"), 0);
    glUniform1i(glGetUniformLocation(warp_program_, "texUV"), 1);
    std::vector<float> row_data(static_cast<size_t>(params.rows) * 9);
    for (uint32_t row = 0; row < params.rows; ++row) {
      for (int col = 0; col < 3; ++col) {
        for (int r = 0; r < 3; ++r) {
          row_data[static_cast<size_t>(row) * 9 + col * 3 + r] =
            static_cast<float>(params.row_matrices[row][r * 3 + col]);
        }
      }
    }
    glUniformMatrix3fv(
      glGetUniformLocation(warp_program_, "rowM"), static_cast<GLsizei>(params.rows),
      GL_FALSE, row_data.data());
    glUniform1i(
      glGetUniformLocation(warp_program_, "warpRows"), static_cast<GLint>(params.rows));
    glUniform1f(
      glGetUniformLocation(warp_program_, "fx"),
      static_cast<float>(params.intrinsics.fx));
    glUniform1f(
      glGetUniformLocation(warp_program_, "fy"),
      static_cast<float>(params.intrinsics.fy));
    glUniform1f(
      glGetUniformLocation(warp_program_, "cx"),
      static_cast<float>(params.intrinsics.cx));
    glUniform1f(
      glGetUniformLocation(warp_program_, "cy"),
      static_cast<float>(params.intrinsics.cy));
    glUniform1f(
      glGetUniformLocation(warp_program_, "k1"),
      static_cast<float>(params.intrinsics.k1));
    glUniform1f(
      glGetUniformLocation(warp_program_, "k2"),
      static_cast<float>(params.intrinsics.k2));
    glUniform1f(
      glGetUniformLocation(warp_program_, "p1"),
      static_cast<float>(params.intrinsics.p1));
    glUniform1f(
      glGetUniformLocation(warp_program_, "p2"),
      static_cast<float>(params.intrinsics.p2));
    glUniform1f(
      glGetUniformLocation(warp_program_, "k3"),
      static_cast<float>(params.intrinsics.k3));
    glUniform2f(
      glGetUniformLocation(warp_program_, "srcSize"),
      static_cast<float>(params.source_width),
      static_cast<float>(params.source_height));
    glUniform2f(
      glGetUniformLocation(warp_program_, "outSize"),
      static_cast<float>(params.output_width),
      static_cast<float>(params.output_height));
    glBindVertexArray(vao_);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

    const bool gpu_yuv = output_target->gpu_yuv_ok;
    if (gpu_yuv) {
      glActiveTexture(GL_TEXTURE0);
      glBindTexture(GL_TEXTURE_2D, rgba_texture_);
      glBindFramebuffer(GL_FRAMEBUFFER, output_target->y_fbo);
      glViewport(0, 0, params.output_width, params.output_height);
      glUseProgram(y_program_);
      glUniform1i(glGetUniformLocation(y_program_, "texRGBA"), 0);
      glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

      glBindFramebuffer(GL_FRAMEBUFFER, output_target->uv_fbo);
      glViewport(0, 0, params.output_width / 2, params.output_height / 2);
      glUseProgram(uv_program_);
      glUniform1i(glGetUniformLocation(uv_program_, "texRGBA"), 0);
      glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    }
    glFinish();
    const int output_fd = request.output.dmabuf_fd();
    if (gpu_yuv) {
      dmabuf_sync(output_fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
      dmabuf_sync(output_fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    } else {
      const size_t pixels = static_cast<size_t>(params.output_width) *
        params.output_height;
      std::vector<uint8_t> rgba(pixels * 4);
      glBindFramebuffer(GL_FRAMEBUFFER, rgba_fbo_);
      glPixelStorei(GL_PACK_ALIGNMENT, 1);
      glReadPixels(
        0, 0, static_cast<GLsizei>(params.output_width),
        static_cast<GLsizei>(params.output_height), GL_RGBA, GL_UNSIGNED_BYTE,
        rgba.data());
      uint8_t * output = static_cast<uint8_t *>(request.output.data());
      if (output == nullptr || request.output.capacity() < params.output_uv_offset * 3 / 2) {
        error = "output buffer missing for CPU NV12 conversion";
        return false;
      }
      dmabuf_sync(output_fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
      auto clamp_byte = [](double value) -> uint8_t {
          if (value < 0.0) {
            return 0;
          }
          if (value > 255.0) {
            return 255;
          }
          return static_cast<uint8_t>(value + 0.5);
        };
      for (uint32_t y = 0; y < params.output_height; ++y) {
        uint8_t * row = output + static_cast<size_t>(y) * params.output_stride;
        const uint8_t * src = rgba.data() +
          static_cast<size_t>(y) * params.output_width * 4;
        for (uint32_t x = 0; x < params.output_width; ++x) {
          const double r = src[x * 4];
          const double g = src[x * 4 + 1];
          const double b = src[x * 4 + 2];
          row[x] = clamp_byte(0.299 * r + 0.587 * g + 0.114 * b);
        }
      }
      const uint32_t uv_width = params.output_width / 2;
      const uint32_t uv_height = params.output_height / 2;
      for (uint32_t y = 0; y < uv_height; ++y) {
        uint8_t * row = output + params.output_uv_offset +
          static_cast<size_t>(y) * params.output_stride;
        for (uint32_t x = 0; x < uv_width; ++x) {
          double r = 0.0;
          double g = 0.0;
          double b = 0.0;
          for (int dy = 0; dy < 2; ++dy) {
            for (int dx = 0; dx < 2; ++dx) {
              const size_t index =
                (static_cast<size_t>(y * 2 + dy) * params.output_width +
                (x * 2 + dx)) * 4;
              r += rgba[index];
              g += rgba[index + 1];
              b += rgba[index + 2];
            }
          }
          r *= 0.25;
          g *= 0.25;
          b *= 0.25;
          row[x * 2] = clamp_byte(-0.168736 * r - 0.331264 * g + 0.5 * b + 127.5);
          row[x * 2 + 1] = clamp_byte(0.5 * r - 0.418688 * g - 0.081312 * b + 127.5);
        }
      }
      dmabuf_sync(output_fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    }
    const GLenum gl_error = glGetError();
    if (gl_error != GL_NO_ERROR) {
      error = "GL error during warp";
      return false;
    }
    return true;
  }

private:
  struct InputTexture
  {
    int fd = -1;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    uint32_t uv_offset = 0;
    GLuint y = 0;
    GLuint uv = 0;
    EGLImage y_image = EGL_NO_IMAGE;
    EGLImage uv_image = EGL_NO_IMAGE;
  };

  struct OutputTarget
  {
    int fd = -1;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    uint32_t uv_offset = 0;
    GLuint y_texture = 0;
    GLuint uv_texture = 0;
    EGLImage y_image = EGL_NO_IMAGE;
    EGLImage uv_image = EGL_NO_IMAGE;
    GLuint y_fbo = 0;
    GLuint uv_fbo = 0;
    bool gpu_yuv_ok = false;
  };

  void destroy_input(InputTexture & texture)
  {
    if (texture.y != 0) {
      glDeleteTextures(1, &texture.y);
    }
    if (texture.uv != 0) {
      glDeleteTextures(1, &texture.uv);
    }
    if (texture.y_image != EGL_NO_IMAGE) {
      eglDestroyImage(display_, texture.y_image);
    }
    if (texture.uv_image != EGL_NO_IMAGE) {
      eglDestroyImage(display_, texture.uv_image);
    }
    texture = InputTexture{};
  }

  void destroy_output(OutputTarget & target)
  {
    if (target.y_fbo != 0) {
      glDeleteFramebuffers(1, &target.y_fbo);
    }
    if (target.uv_fbo != 0) {
      glDeleteFramebuffers(1, &target.uv_fbo);
    }
    if (target.y_texture != 0) {
      glDeleteTextures(1, &target.y_texture);
    }
    if (target.uv_texture != 0) {
      glDeleteTextures(1, &target.uv_texture);
    }
    if (target.y_image != EGL_NO_IMAGE) {
      eglDestroyImage(display_, target.y_image);
    }
    if (target.uv_image != EGL_NO_IMAGE) {
      eglDestroyImage(display_, target.uv_image);
    }
    target = OutputTarget{};
  }

  bool ensure_rgba_target(uint32_t width, uint32_t height, std::string & error)
  {
    if (rgba_width_ == width && rgba_height_ == height && rgba_texture_ != 0) {
      return true;
    }
    if (rgba_texture_ != 0) {
      glDeleteTextures(1, &rgba_texture_);
      rgba_texture_ = 0;
    }
    if (rgba_fbo_ != 0) {
      glDeleteFramebuffers(1, &rgba_fbo_);
      rgba_fbo_ = 0;
    }
    glGenTextures(1, &rgba_texture_);
    glBindTexture(GL_TEXTURE_2D, rgba_texture_);
    glTexImage2D(
      GL_TEXTURE_2D, 0, GL_RGBA8, static_cast<GLsizei>(width),
      static_cast<GLsizei>(height), 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenFramebuffers(1, &rgba_fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, rgba_fbo_);
    glFramebufferTexture2D(
      GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, rgba_texture_, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
      error = "internal RGBA framebuffer incomplete";
      return false;
    }
    rgba_width_ = width;
    rgba_height_ = height;
    return true;
  }

  InputTexture * ensure_input_texture(
    const FrameLease & lease, const EisWarpParams & params, std::string & error)
  {
    const int fd = lease.dmabuf_fd();
    if (fd < 0) {
      error = "input lease has no dmabuf";
      return nullptr;
    }
    const uint32_t width = params.source_width;
    const uint32_t height = params.source_height;
    const uint32_t stride = params.source_stride;
    const uint32_t uv_offset = params.source_uv_offset;
    auto it = input_cache_.find(fd);
    if (it != input_cache_.end()) {
      InputTexture & existing = it->second;
      if (existing.width == width && existing.height == height &&
        existing.stride == stride && existing.uv_offset == uv_offset)
      {
        return &existing;
      }
      destroy_input(existing);
      input_cache_.erase(it);
    }
    InputTexture texture;
    texture.fd = fd;
    texture.width = width;
    texture.height = height;
    texture.stride = stride;
    texture.uv_offset = uv_offset;
    texture.y_image = create_dmabuf_image(
      display_, fd, DRM_FORMAT_R8, 0, stride, width, height);
    texture.uv_image = create_dmabuf_image(
      display_, fd, DRM_FORMAT_GR88, uv_offset, stride, width / 2, height / 2);
    if (texture.y_image == EGL_NO_IMAGE || texture.uv_image == EGL_NO_IMAGE) {
      error = "failed to import input dmabuf as EGLImage";
      destroy_input(texture);
      return nullptr;
    }
    glGenTextures(1, &texture.y);
    glGenTextures(1, &texture.uv);
    if (!attach_texture(GL_TEXTURE_2D, texture.y, texture.y_image, false) ||
      !attach_texture(GL_TEXTURE_2D, texture.uv, texture.uv_image, false))
    {
      error = "failed to create input textures";
      destroy_input(texture);
      return nullptr;
    }
    auto inserted = input_cache_.emplace(fd, texture);
    return &inserted.first->second;
  }

  OutputTarget * ensure_output_target(
    const FrameLease & lease, const EisWarpParams & params, std::string & error)
  {
    const int fd = lease.dmabuf_fd();
    if (fd < 0) {
      error = "output lease has no dmabuf";
      return nullptr;
    }
    const uint32_t width = params.output_width;
    const uint32_t height = params.output_height;
    const uint32_t stride = params.output_stride;
    const uint32_t uv_offset = params.output_uv_offset;
    auto it = output_cache_.find(fd);
    if (it != output_cache_.end()) {
      OutputTarget & existing = it->second;
      if (existing.width == width && existing.height == height &&
        existing.stride == stride && existing.uv_offset == uv_offset)
      {
        return &existing;
      }
      destroy_output(existing);
      output_cache_.erase(it);
    }
    OutputTarget target;
    target.fd = fd;
    target.width = width;
    target.height = height;
    target.stride = stride;
    target.uv_offset = uv_offset;
    target.y_image = create_dmabuf_image(
      display_, fd, DRM_FORMAT_R8, 0, stride, width, height);
    target.uv_image = create_dmabuf_image(
      display_, fd, DRM_FORMAT_GR88, uv_offset, stride, width / 2, height / 2);
    if (target.y_image != EGL_NO_IMAGE && target.uv_image != EGL_NO_IMAGE) {
      glGenTextures(1, &target.y_texture);
      glGenTextures(1, &target.uv_texture);
      if (attach_texture(GL_TEXTURE_2D, target.y_texture, target.y_image, true) &&
        attach_texture(GL_TEXTURE_2D, target.uv_texture, target.uv_image, true))
      {
        glGenFramebuffers(1, &target.y_fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, target.y_fbo);
        glFramebufferTexture2D(
          GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
          target.y_texture, 0);
        const bool y_ok =
          glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
        glGenFramebuffers(1, &target.uv_fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, target.uv_fbo);
        glFramebufferTexture2D(
          GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
          target.uv_texture, 0);
        const bool uv_ok =
          glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
        target.gpu_yuv_ok = y_ok && uv_ok;
      }
    }
    auto inserted = output_cache_.emplace(fd, target);
    return &inserted.first->second;
  }

  std::string device_;
  int drm_fd_ = -1;
  struct gbm_device * gbm_ = nullptr;
  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLConfig config_ = nullptr;
  EGLContext context_ = EGL_NO_CONTEXT;
  GLuint warp_program_ = 0;
  GLuint y_program_ = 0;
  GLuint uv_program_ = 0;
  GLuint vao_ = 0;
  GLuint vbo_ = 0;
  GLuint rgba_texture_ = 0;
  GLuint rgba_fbo_ = 0;
  uint32_t rgba_width_ = 0;
  uint32_t rgba_height_ = 0;
  std::unordered_map<int, InputTexture> input_cache_;
  std::unordered_map<int, OutputTarget> output_cache_;
  bool initialized_ = false;
};
#else
class GpuEisWarpBackend : public WarpBackend
{
public:
  explicit GpuEisWarpBackend(std::string device)
  : device_(std::move(device))
  {
  }

  const char * name() const override {return "gles-unavailable";}
  bool init(std::string & error) override
  {
    error = "GPU EIS backend not built (EGL/GLES/gbm/libdrm missing)";
    return false;
  }
  bool warp(const EisWarpRequest &, std::string & error) override
  {
    error = "GPU EIS backend not built";
    return false;
  }
  void shutdown() override {}

private:
  std::string device_;
};
#endif

std::unique_ptr<WarpBackend> make_gpu_eis_warp_backend(const std::string & device)
{
  return std::make_unique<GpuEisWarpBackend>(device);
}
}  // namespace robot_webrtc::av
