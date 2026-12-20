#ifndef UF_ROBOT_HARDWARE_RT_THREAD_HELPER_H_
#define UF_ROBOT_HARDWARE_RT_THREAD_HELPER_H_

#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <string>

#if defined(__linux__)
#include <dirent.h>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#endif

namespace uf_robot_hardware
{
    struct RtPromoteResult
    {
        int status;    // >0: threads promoted, 0: caller not RT or no match, <0: -errno
        int policy;    // caller scheduling policy
        int priority;  // caller scheduling priority
    };

    inline bool is_realtime_policy(int policy)
    {
#if defined(__linux__)
        return policy == SCHED_FIFO || policy == SCHED_RR;
#else
        (void)policy;
        return false;
#endif
    }

    inline std::string trim_comm(const std::string & raw)
    {
        size_t end = raw.size();
        while (end > 0 && (raw[end - 1] == '\n' || raw[end - 1] == '\r')) {
            --end;
        }
        return raw.substr(0, end);
    }

    // Matches the scheduling policy and priority of every thread in the current
    // process whose /proc/self/task/<tid>/comm equals target_comm to the
    // calling thread. No-op when the caller is not SCHED_FIFO/SCHED_RR.
    inline RtPromoteResult promote_threads_named(const char * target_comm)
    {
        RtPromoteResult out{0, 0, 0};
#if defined(__linux__)
        if (target_comm == nullptr || target_comm[0] == '\0') {
            return out;
        }
        struct sched_param param{};
        int policy = 0;
        int rc = pthread_getschedparam(pthread_self(), &policy, &param);
        if (rc != 0) {
            out.status = -rc;
            return out;
        }
        out.policy = policy;
        out.priority = param.sched_priority;
        if (!is_realtime_policy(policy)) {
            return out;
        }

        DIR * dir = opendir("/proc/self/task");
        if (dir == nullptr) {
            out.status = -(errno ? errno : EIO);
            return out;
        }
        int promoted = 0;
        int first_err = 0;
        struct dirent * entry = nullptr;
        while ((entry = readdir(dir)) != nullptr) {
            if (entry->d_name[0] == '.' || !std::isdigit(static_cast<unsigned char>(entry->d_name[0]))) {
                continue;
            }
            char * endptr = nullptr;
            long tid = std::strtol(entry->d_name, &endptr, 10);
            if (endptr == entry->d_name || *endptr != '\0' || tid <= 0) {
                continue;
            }
            std::string comm_path = std::string("/proc/self/task/") + entry->d_name + "/comm";
            std::ifstream comm_file(comm_path.c_str());
            if (!comm_file.is_open()) {
                continue;
            }
            std::string comm;
            if (!std::getline(comm_file, comm)) {
                continue;
            }
            if (trim_comm(comm) != target_comm) {
                continue;
            }
            if (sched_setscheduler(static_cast<pid_t>(tid), policy, &param) == 0) {
                ++promoted;
            } else if (first_err == 0) {
                first_err = errno ? errno : EPERM;
            }
        }
        closedir(dir);
        if (promoted > 0) {
            out.status = promoted;
        } else if (first_err != 0) {
            out.status = -first_err;
        }
#else
        (void)target_comm;
#endif
        return out;
    }
}  // namespace uf_robot_hardware

#endif  // UF_ROBOT_HARDWARE_RT_THREAD_HELPER_H_
