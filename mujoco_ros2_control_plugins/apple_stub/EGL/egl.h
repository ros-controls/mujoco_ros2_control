// macOS has no EGL. The camera plugin's headless path is mapped onto CGL, which needs no window or main thread.
#pragma once
#include <OpenGL/OpenGL.h>
typedef void* EGLDisplay;
typedef CGLContextObj EGLContext;
typedef void* EGLSurface;
typedef void* EGLConfig;
typedef int EGLint;
typedef unsigned EGLBoolean;
#define EGL_NO_DISPLAY nullptr
#define EGL_NO_CONTEXT nullptr
#define EGL_NO_SURFACE nullptr
#define EGL_DEFAULT_DISPLAY nullptr
enum
{
  EGL_PLATFORM_SURFACELESS_MESA,
  EGL_CLIENT_APIS,
  EGL_VENDOR,
  EGL_SURFACE_TYPE,
  EGL_PBUFFER_BIT,
  EGL_RED_SIZE,
  EGL_GREEN_SIZE,
  EGL_BLUE_SIZE,
  EGL_ALPHA_SIZE,
  EGL_DEPTH_SIZE,
  EGL_RENDERABLE_TYPE,
  EGL_OPENGL_BIT,
  EGL_NONE,
  EGL_OPENGL_API,
  EGL_WIDTH,
  EGL_HEIGHT
};
inline EGLDisplay eglGetPlatformDisplay(int, void*, const void*)
{
  static int d;
  return &d;
}
inline EGLBoolean eglInitialize(EGLDisplay, EGLint* major, EGLint* minor)
{
  *major = 1;
  *minor = 0;
  return 1;
}
inline EGLint eglGetError()
{
  return 0;
}
inline const char* eglQueryString(EGLDisplay, int)
{
  return "Apple CGL";
}
inline EGLBoolean eglChooseConfig(EGLDisplay, const EGLint*, EGLConfig*, EGLint, EGLint* n)
{
  *n = 1;
  return 1;
}
inline EGLBoolean eglBindAPI(int)
{
  return 1;
}
inline EGLContext eglCreateContext(EGLDisplay, EGLConfig, EGLContext, const EGLint*)
{
  const CGLPixelFormatAttribute attribs[] = { kCGLPFAOpenGLProfile, (CGLPixelFormatAttribute)kCGLOGLPVersion_Legacy,
                                              kCGLPFAColorSize,     (CGLPixelFormatAttribute)24,
                                              kCGLPFADepthSize,     (CGLPixelFormatAttribute)24,
                                              kCGLPFAAccelerated,   (CGLPixelFormatAttribute)0 };
  CGLPixelFormatObj format = nullptr;
  GLint count = 0;
  CGLContextObj context = nullptr;
  if (CGLChoosePixelFormat(attribs, &format, &count) != kCGLNoError || !format)
    return nullptr;
  CGLCreateContext(format, nullptr, &context);
  CGLDestroyPixelFormat(format);
  return context;
}
inline EGLSurface eglCreatePbufferSurface(EGLDisplay, EGLConfig, const EGLint*)
{
  static int s;
  return &s;
}
inline EGLBoolean eglMakeCurrent(EGLDisplay, EGLSurface, EGLSurface, EGLContext context)
{
  return CGLSetCurrentContext(context) == kCGLNoError;
}
inline EGLBoolean eglDestroyContext(EGLDisplay, EGLContext context)
{
  return CGLDestroyContext(context) == kCGLNoError;
}
inline EGLBoolean eglDestroySurface(EGLDisplay, EGLSurface)
{
  return 1;
}
inline EGLBoolean eglTerminate(EGLDisplay)
{
  return 1;
}
inline EGLBoolean eglSwapBuffers(EGLDisplay, EGLSurface)
{
  return 1;
}
