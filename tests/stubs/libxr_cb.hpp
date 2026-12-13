#pragma once
#include <functional>

namespace LibXR {
template <class... Args> class Callback {
public:
  template <class F, class T> static Callback Create(F f, T value) {
    Callback cb;
    cb.fn_ = [=](bool isr, Args... args) { f(isr, value, args...); };
    return cb;
  }
  bool Empty() const { return !fn_; }
  void Run(bool isr, Args... args) const {
    if (fn_) fn_(isr, args...);
  }
private:
  std::function<void(bool, Args...)> fn_;
};
} // namespace LibXR
