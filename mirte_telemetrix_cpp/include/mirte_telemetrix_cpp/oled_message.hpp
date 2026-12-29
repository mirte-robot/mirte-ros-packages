#pragma once
// Your own message on the whole OLED: mirte_oled_message (mirte-install-scripts)
// writes it to /run/mirte/oled_message, and the default screen script shows it instead of
// the status (default_screen.sh). The default screen only updates every few
// seconds, so the ROS OLED module and the OLED status daemon (tmx_oled_tool)
// watch the file with inotify, and update the screen right away when it
// changes.
#include <cstring>
#include <sys/inotify.h>
#include <unistd.h>

namespace mirte_oled_message {

inline const char *const MESSAGE_DIR = "/run/mirte";
inline const char *const MESSAGE_NAME = "oled_message";

class Watcher {
public:
  Watcher() {
    this->fd = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    this->add_watch();
  }
  ~Watcher() {
    if (this->fd >= 0) {
      close(this->fd);
    }
  }
  Watcher(const Watcher &) = delete;
  Watcher &operator=(const Watcher &) = delete;

  // True when the message was written or removed since the last call. Does not
  // wait: call it regularly (e.g. every 50 ms).
  bool changed() {
    if (this->fd < 0) {
      return false;
    }
    if (this->watch < 0) {
      // MESSAGE_DIR was not there yet (early in the boot)
      return this->add_watch();
    }
    bool message_changed = false;
    alignas(inotify_event) char buffer[4096];
    ssize_t length;
    while ((length = read(this->fd, buffer, sizeof(buffer))) > 0) {
      for (char *p = buffer; p < buffer + length;) {
        auto *event = reinterpret_cast<inotify_event *>(p);
        if (event->len > 0 && std::strcmp(event->name, MESSAGE_NAME) == 0) {
          message_changed = true;
        }
        if (event->mask & IN_IGNORED) {
          this->watch = -1; // MESSAGE_DIR was removed: watch it again later
        }
        p += sizeof(inotify_event) + event->len;
      }
    }
    return message_changed;
  }

private:
  int fd = -1;
  int watch = -1;

  // Returns true when watching started now, as the message may be there
  // already
  bool add_watch() {
    if (this->fd < 0) {
      return false;
    }
    // Written in one go (temporary file + rename), or removed
    this->watch = inotify_add_watch(
        this->fd, MESSAGE_DIR,
        IN_CLOSE_WRITE | IN_MOVED_TO | IN_DELETE | IN_MOVED_FROM);
    return this->watch >= 0;
  }
};

} // namespace mirte_oled_message
