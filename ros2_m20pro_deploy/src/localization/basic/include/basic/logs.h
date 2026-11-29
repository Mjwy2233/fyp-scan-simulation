/**
 * @file logs.h
 * @author Liansheng Wang (lswang@mail.ecust.edu.cn)
 * @version 0.1
 * @date 2023-10-06
 * @copyright Copyright (c) 2023
 */

#ifndef CUSTOM_LOG_H_
#define CUSTOM_LOG_H_

#include <ctime>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <filesystem>
#ifdef HAVE_GLOG
#include <glog/logging.h>
#ifdef HAVE_GFLAGS
#include <gflags/gflags.h>
#endif
using namespace google;
#else
namespace BASIC {
class StdLogStream {
public:
  StdLogStream(const char* level, std::ostream& out) : out_(out) {
    out_ << "[" << level << "] ";
  }
  ~StdLogStream() {
    out_ << "\n" << std::flush;
  }
  template <typename T>
  StdLogStream& operator<<(const T& value) {
    out_ << value;
    return *this;
  }
  StdLogStream& operator<<(std::ostream& (*manip)(std::ostream&)) {
    out_ << manip;
    return *this;
  }
private:
  std::ostream& out_;
};
}  // namespace BASIC
#ifndef LOG
#define BASIC_LOG_INFO BASIC::StdLogStream("INFO", std::cout)
#define BASIC_LOG_WARNING BASIC::StdLogStream("WARN", std::cerr)
#define BASIC_LOG_ERROR BASIC::StdLogStream("ERROR", std::cerr)
#define BASIC_LOG_FATAL BASIC::StdLogStream("FATAL", std::cerr)
#define LOG(severity) BASIC_LOG_##severity
#endif
#endif

namespace BASIC {

#define RESET "\033[0m"
#define RED "\033[31m"
#define GREEN "\033[32m"
#define YELLOW "\033[33m"
#define BLUE "\033[34m"
#define MAGENTA "\033[35m"
#define CYAN "\033[36m"
#define WHITE "\033[37m"

#define gINFO(msg) LOG(INFO) << GREEN << " ---> "<< msg << RESET
#define gWARNING(msg) LOG(WARNING) << YELLOW << " ---> "<< msg << RESET
#define gERROR(msg) LOG(ERROR) << RED << " ---> "<< msg << RESET


void init_log();

void init_log_dir(std::string log_dir);


}  // namespace LI2Sup
#endif