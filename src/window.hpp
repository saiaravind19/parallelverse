/**
 * @file window.hpp
 * @brief Window: the GLFW window with ImGui in it.
 */
#pragma once

struct GLFWwindow;

namespace sim2d {

/// Opens the window, switches full screen, and starts and ends every frame.
class Window {
public:
    Window() = default;
    Window(const Window &) = delete;
    Window &operator=(const Window &) = delete;
    ~Window();

    /// Open it. False (with a message on stderr) if there is no screen.
    bool open(const char *title);

    /// The user closed it.
    bool closed() const;

    /// Seconds since the window was opened, in real time.
    double seconds() const;

    /// Read keyboard and mouse. F11 switches full screen, Esc leaves it.
    void pollInput();

    /// Start drawing a frame. Everything drawn with ImGui after this belongs to it.
    void beginFrame();

    /// Show the frame. Waits for the screen.
    void endFrame();

    /// Go to full screen on the main monitor, or back to the old position and size.
    void toggleFullscreen();

    /// Full screen now.
    bool fullscreen() const { return fullscreen_; }

    /// Put the window into the dock or task bar.
    void minimise();

private:
    static constexpr int kWidth = 1280;  ///< first window width (px)
    static constexpr int kHeight = 800;  ///< first window height (px)

    GLFWwindow *window_ = nullptr;
    bool gui_ = false;                   ///< ImGui has been set up
    bool fullscreen_ = false;
    bool f11Down_ = false;               ///< F11 was held in the last frame
    int savedX_ = 100, savedY_ = 100;    ///< position to come back to (px)
    int savedW_ = kWidth, savedH_ = kHeight; ///< size to come back to (px)
};

}
