// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// \file

/// \file
/// \brief A program a test of the graph runs, ended with the test whatever happens.

#ifndef RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__GRAPHTESTPROCESS_HPP_
#define RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__GRAPHTESTPROCESS_HPP_

#include <fcntl.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <stdexcept>
#include <string>
#include <vector>

namespace graph_testing
{

class Process
{
public:
  /// Runs `command` (a full path and its arguments) with this environment.
  explicit Process(const std::vector<std::string> & command, const std::string & log = "/dev/null")
  {
    std::vector<char *> argv;
    for (const auto & word : command) {
      argv.push_back(const_cast<char *>(word.c_str()));
    }
    argv.push_back(nullptr);
    const pid_t parent = getpid();
    pid_ = fork();
    if (pid_ < 0) {throw std::runtime_error("fork");}
    if (pid_ == 0) {
      prctl(PR_SET_PDEATHSIG, SIGKILL);
      if (getppid() != parent) {_exit(127);}
      const int out = open(log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
      dup2(out, STDOUT_FILENO);
      dup2(out, STDERR_FILENO);
      execv(argv[0], argv.data());
      _exit(127);
    }
  }

  ~Process() {end(SIGKILL);}

  Process(const Process &) = delete;
  Process & operator=(const Process &) = delete;

  /// Sends a signal and waits for it to end; its status, as waitpid says it.
  int end(int signal)
  {
    if (pid_ <= 0) {return status_;}
    kill(pid_, signal);
    while (waitpid(pid_, &status_, 0) < 0 && errno == EINTR) {}
    pid_ = -1;
    return status_;
  }

  void stop() {kill(pid_, SIGSTOP);}
  void go_on() {kill(pid_, SIGCONT);}

  [[nodiscard]] bool running()
  {
    if (pid_ > 0 && waitpid(pid_, &status_, WNOHANG) == pid_) {pid_ = -1;}
    return pid_ > 0;
  }

private:
  pid_t pid_ {-1};
  int status_ {0};
};

}  // namespace graph_testing

#endif  // RECOVERIES__EASYNAV_DIAGNOSTIC_RECOVERY__TESTS__EVALUATORS__GRAPHTESTPROCESS_HPP_
