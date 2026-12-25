/**
 *  @file pid.cpp
 *  @author Miguel Saavedra (miguel.saaruiz@gmail@gmail.com)
 *  @brief PID controller implementation
 *  @version 0.1
 *  @date 05-01-2020
 *
 *  Copyright (c) 2020 Miguel Saavedra
 *
 *  Permission is hereby granted, free of charge, to any person obtaining a copy
 *  of this software and associated documentation files (the "Software"), to deal
 *  in the Software without restriction, including without limitation the rights
 *  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *  copies of the Software, and to permit persons to whom the Software is
 *  furnished to do so, subject to the following conditions:
 *
 *  The above copyright notice and this permission notice shall be included in all
 *  copies or substantial portions of the Software.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *  SOFTWARE.
 */
#include "landing_detection/pid.h"

#include <algorithm>

double PID::calculate(double error, double dt)
{
  const double derivative = started_ ? (error - previous_error_) / dt : 0.0;
  const double step = started_ ? 0.5 * (previous_error_ + error) * dt : 0.0;
  previous_error_ = error;
  started_ = true;

  const double output = kp_ * error + ki_ * (integral_ + step) + kd_ * derivative;
  const double clamped = std::max(-limit_, std::min(limit_, output));
  if (output == clamped)  // Stop integrating while saturated
    integral_ += step;
  return clamped;
}

void PID::reset()
{
  integral_ = 0.0;
  started_ = false;
}
