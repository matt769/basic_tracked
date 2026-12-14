#include <Arduino.h>

// Need to explicitly call `update` after setting the display type
struct Led {
  uint8_t pin_;
  enum class Mode {
    OFF, SOLID, BLINK, SINGLE
  } mode_ = Mode::OFF;
  uint8_t state_ = false;
  uint32_t time_on_ms_ = 0;
  uint32_t time_off_ms_ = 0;
  uint32_t last_changed_ = 0;
  Led(const uint8_t pin) : pin_(pin) {}
  void setup() {
    pinMode(pin_, OUTPUT);
    last_changed_ = millis();
  }
  void off() {
    mode_ = Mode::OFF;
  }
  void solid() {
    mode_ = Mode::SOLID;
  }
  void blink(uint32_t time_on_ms, uint32_t time_off_ms) {
    // Don't mess with anything if we try to set the same settings as already exist
    if (mode_ == Mode::BLINK && time_on_ms_ == time_on_ms && time_off_ms_ == time_off_ms) {
      return;
    }
    mode_ = Mode::BLINK;
    time_on_ms_ = time_on_ms;
    time_off_ms_ = time_off_ms;
    last_changed_ = 0;
  }
  // Will be lost (visibly) if called when LED is fully on
  void single_flash(uint32_t time_on_ms) {
    mode_ = Mode::SINGLE;
    time_on_ms_ = time_on_ms;
  }
  //
  void update(uint32_t time_now) {
    uint8_t required_state = state_;
    if (mode_ == Mode::SOLID) {
      required_state = 1;
    } else if (mode_ == Mode::OFF) {
      required_state = 0; 
    } else if (mode_ == Mode::BLINK) {
      uint32_t time_since_change = time_now - last_changed_;
      if (state_ == 1 && time_since_change >  time_on_ms_) {
        required_state = 0;
      } else if (state_ == 0 && time_since_change >  time_off_ms_) {
        required_state = 1;
      }
    } else if (mode_ == Mode::SINGLE) {
      uint32_t time_since_change = time_now - last_changed_;
      if (state_ == 0 && time_on_ms_ > 0) {
        required_state = 1;
      } else if (state_ == 1 && time_since_change >  time_on_ms_) {
        required_state = 0;
        time_on_ms_ = 0;
      }
    }
    if (state_ != required_state) {
      digitalWrite(pin_, required_state);
      state_ = required_state;
      last_changed_ = time_now;
    }
    
  }
  void update() {
    update(millis());
  }
};