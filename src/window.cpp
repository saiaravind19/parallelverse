/**
 * @file window.cpp
 * @brief Implementation of Window.
 */
#define GL_SILENCE_DEPRECATION
#include "window.hpp"

#include <cstdio>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>

namespace sim2d {

bool Window::open(const char *title)
{
    if (!glfwInit()) {
        fprintf(stderr, "glfwInit failed\n");
        return false;
    }
    glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);
#ifdef __APPLE__
    // macOS only offers OpenGL 3.2+ core profiles.
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#endif
    window_ = glfwCreateWindow(kWidth, kHeight, title, nullptr, nullptr);
    if (!window_) {
        fprintf(stderr, "could not create window (is DISPLAY set?)\n");
        return false;
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui_ImplGlfw_InitForOpenGL(window_, true);
#ifdef __APPLE__
    ImGui_ImplOpenGL3_Init("#version 150");
#else
    ImGui_ImplOpenGL3_Init("#version 130");
#endif
    gui_ = true;
    return true;
}

Window::~Window()
{
    if (gui_) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
    }
    if (window_) glfwDestroyWindow(window_);
    glfwTerminate();
}

bool Window::closed() const { return glfwWindowShouldClose(window_); }

double Window::seconds() const { return glfwGetTime(); }

void Window::minimise() { glfwIconifyWindow(window_); }

void Window::toggleFullscreen()
{
    if (!fullscreen_) {
        glfwGetWindowPos(window_, &savedX_, &savedY_);
        glfwGetWindowSize(window_, &savedW_, &savedH_);
        GLFWmonitor *mon = glfwGetPrimaryMonitor();
        const GLFWvidmode *mode = mon ? glfwGetVideoMode(mon) : nullptr;
        if (!mode) return;
        glfwSetWindowMonitor(window_, mon, 0, 0, mode->width, mode->height,
                             mode->refreshRate);
        fullscreen_ = true;
    } else {
        glfwSetWindowMonitor(window_, nullptr, savedX_, savedY_, savedW_, savedH_, 0);
        fullscreen_ = false;
    }
    glfwSwapInterval(1);
}

void Window::pollInput()
{
    glfwPollEvents();
    const bool f11 = glfwGetKey(window_, GLFW_KEY_F11) == GLFW_PRESS;
    if (f11 && !f11Down_) toggleFullscreen();
    f11Down_ = f11;
    if (fullscreen_ && glfwGetKey(window_, GLFW_KEY_ESCAPE) == GLFW_PRESS) toggleFullscreen();
}

void Window::beginFrame()
{
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
}

void Window::endFrame()
{
    ImGui::Render();
    int width, height;
    glfwGetFramebufferSize(window_, &width, &height);
    glViewport(0, 0, width, height);
    glClearColor(0.1f, 0.1f, 0.12f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window_);
}

}
