#include "write_ppm.h"

#include <fstream>
#include <string>
#include <cassert>
#include <iostream>
#include <sstream>
#include <ctime>
#include <chrono>
#include <iomanip>


std::string get_timestamp(void)
{
    auto now = std::chrono::system_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(now);

    std::ostringstream oss;
    oss << std::put_time(std::localtime(&t), "%Y-%m-%d_%H-%M-%S");

    return oss.str();
}


bool write_ppm(const std::string & filename, const std::vector<unsigned char> & frame, const int width ,const int height)
{
    /* 
    * std::ofstream stands for output file stream, and it is a simple and standard way to
    * perform stream-like file I/O in C++. 
    */
    std::ofstream file(filename, std::ios::binary);

    if (!file) {
      std::cerr << "Could not open " << filename << std::endl;
      return false;
    }

    /* Write the header */
    std::string magic = "P6";
    file << magic << "\n";
    file << width << " " << height << "\n";
    file << "255\n";
    
    /* Write raw bytes from the frame vector */
    file.write(reinterpret_cast<const char *>(frame.data()), frame.size() * sizeof(unsigned char));
    
    bool status = file.good();
    file.close();

    return status;
}
