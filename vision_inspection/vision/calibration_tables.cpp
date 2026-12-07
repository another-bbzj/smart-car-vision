// 独立编译单元：把 4.9 MB 畸变逆映射查表（614,400 个浮点常量）预编译成单个 .o 缓存，
// 避免每次改 main.cpp / img_handle.hpp 都重新解析 4.9 MB 文本数组。
extern const float UndistInverseMapH[480][640];
extern const float UndistInverseMapW[480][640];

#include "calibration/UndistInverseMapH.txt"
#include "calibration/UndistInverseMapW.txt"
