#include <iostream>
#include <string>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <cstdlib>

class TimestampConverter
{
public:
    /**
     * 将 Unix 时间戳转换为 timedatectl 接受的格式
     * @param timestamp Unix 时间戳（秒）
     * @return 格式化字符串 "YYYY-MM-DD HH:MM:SS"
     */
     static std::string timestampToTimedatectlFormat(time_t timestamp) {
        struct tm* timeinfo = localtime(&timestamp);
        
        std::ostringstream oss;
        oss << std::put_time(timeinfo, "%Y-%m-%d %H:%M:%S");
        
        return oss.str();
    }
    
    /**
     * 将毫秒时间戳转换为 timedatectl 格式
     */
    static std::string millisecondsToTimedatectlFormat(long long milliseconds) {
        time_t seconds = milliseconds / 1000;
        return timestampToTimedatectlFormat(seconds);
    }
    
    /**
     * 使用时间戳设置系统时间
     */
    static bool setTimeByTimestamp(time_t timestamp) {
        std::string datetime = timestampToTimedatectlFormat(timestamp);
        
        // 构建命令
        std::string command = "sudo timedatectl set-time \"" + datetime + "\"";
    
        int result = system(command.c_str());
        return result == 0;
    }
};