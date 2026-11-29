#include "basic/logs.h"

namespace BASIC {

void init_log(){
#if defined(HAVE_GLOG) && defined(HAVE_GFLAGS)
  FLAGS_logbufsecs = 0;
  FLAGS_minloglevel = google::INFO;
  FLAGS_alsologtostderr = true;
#endif
}


void init_log_dir(std::string log_dir){
#if defined(HAVE_GLOG) && defined(HAVE_GFLAGS)
  FLAGS_logbufsecs = 0;
  FLAGS_minloglevel = google::INFO;
  FLAGS_alsologtostderr = true;
  FLAGS_log_dir = log_dir;
#else
  (void)log_dir;
#endif
}

}