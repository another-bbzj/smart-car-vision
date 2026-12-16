# 弯道单边与视野有限

## 从一侧边界生成中线

- 第21届龙芯走马观碑项目先看补线前左右各丢了多少行，少丢的一侧优先。得分相同用搜到的边点数，完全平分沿用上一选择，切换需候选连续4帧。[可靠边选择](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L646-L701)
- 标定地面单应矩阵后，在俯视图中用相邻前后点求切线，跳过断裂段，法向朝赛道内侧平移。偏移同时改变横纵坐标，能贴合倾斜的弯道。该车标定偏移 22.5 IPM 像素、重采样间隔 3.9 像素，不能通用。[中线实现](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L966-L1009) [标定配置](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/smartcar_params.hpp#L203-L220)
- 第17届百度智慧组的 Python 实现可作对照。左右边各自以法向移半个赛道宽（该项目数值为134）；存在的一侧即可供点，最后汇合、按纵坐标排序并分段平均。[calculate_middle](https://github.com/ming-bot/17th-BaiDu-Wise-Lane-Line-Detection/blob/ae357ce4eee9bd82c23f34c4423c6d60260be1b5/test_cruise.py#L436-L485)

## 可见距离短时的控制

- 龙芯项目保留从近到远的第一段连续中线，跨越大跳变立即截断。控制路径接车身参考点，有至少8个连续点时才尝试按末点与倒数第7点的方向延至画面边界，随后重采样。外推只在控制副本进行；原始可见终点另外记录。[路径控制](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/car_control.cpp#L469-L535)
- 几何预瞄半径按路况调节，直道50.2、缓弯42、急弯40，单位是本车的 IPM 像素。丢线状态试双边中线兜底，再失败时目标航向等于当前航向。是当前周期的目标，不能描述为无限期持有最后一次转角。[配置](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/smartcar_params.hpp#L241-L248) [兜底代码](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/car_control.cpp#L964-L997)

## 工程推导和未知量

- 观察范围外的未来形状没有像素证据；盲区中同时可能存在正常弯、环岛入口、斜十字。外推给控制过渡，元素判断应等待新证据。若实测可见距离短，可将地面有效前视距离除以车速作为机动时间，对照从取帧到转向响应的总延迟；等式是物理量推导。相机视场、安装俯角与车速的具体值须在本车测定。
