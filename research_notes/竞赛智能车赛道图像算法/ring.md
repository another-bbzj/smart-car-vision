# 环岛的识别、引导与退出

- 龙芯走马观碑组项目在八邻域搜边之后，按图像行统计左右边贴近画框的行数，再运行 Island_Detect。左环候选要求右边单调连续、左边中断且丢线在 20 到 70 行之间、搜索够远，还要有左下角点。同方向连续三帧才确认；这是该车阈值。已确认源码：[左环入口](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L3987-L4050)。
- 左环状态 1～2 根据左下角点或左边线单调性变化处修左边界，状态 3 搜最短白列以构造右边界，引导车辆进入规划分支，累计左转越过 50° 后进状态 4。[逐阶段补线](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L4054-L4137)
- 左环状态 4 累计左转超过 250° 并出现右下角或指定区间的右边折点，开启出环补线；源码另设累计 360° 兜底。状态 5 用右下角或记住的折点重建右边，状态 6 延长左边，其中一边的丢线行数低于阈值后退出。[出口补线](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L4139-L4222)
- 环岛入口确认、处理和退出冷却时段都优先于十字补线，防止在合成边界上检测到虚假元素。[调用顺序](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L4903-L4927)
- 对比十六届全向组 ittuann，作者说明用内侧电感确认入口、摄像头补线、陀螺仪 Z 轴积分限制识别出口的时段，退出后短时屏蔽重复判断。该仓库未发布摄像头部分，依据是作者技术文章，非视觉源码。[作者说明](https://ittuann.github.io/2021/08/28/CarElement.html) [开源范围](https://github.com/ittuann/Enterprise_E#readme)
- 工程推论：小视野看不到出口时，角度能够限制搜索时段，不能定位未知出口；现场应按连续帧回放验证阈值。未实测两车。
