# 十字路口如何识别和穿越

## 如何区分路口、弯道和偶发断线？

第十五届双车组三轮的 70×186 上位机 C# 实现按近段、远段描边。在两侧近段可见的一个十字判定分支，要求错误标记清零、两侧都找到拐点、两侧各自有足够多向外横走的轮廓点或轮廓较短、两侧直线误差较小。已判十字且任一边仍很短时可以维持该类型。只剩一个近端起点时另有分支，会搜索对侧远段角点并验证另一条远边能否追踪，因而斜入时无需强迫四角同时出现。代码内像素阈值只对应此分辨率。[双方判据](https://github.com/LeviKing98/SmartCar/blob/d443a2dae9dcf2f29031e7da05f1dc87f2bb3c25/ImageProcess.cs#L5382-L5392) · [单侧起点分支](https://github.com/LeviKing98/SmartCar/blob/d443a2dae9dcf2f29031e7da05f1dc87f2bb3c25/ImageProcess.cs#L5451-L5475)

## 缺口怎么补？

`CrossLine_Scan` 按近边两侧、单侧、全部不可见四种情况重新找远段种子。`Cro_Deal` 对每侧单独处理：近角与远角均有，直线连接同侧两角；只有远角，拟合远角邻近的一小段真边向车回拉；只有近角且满足对侧约束，拟合入路边向前延伸。远端两角的横坐标差小于 20 时，代码退回普通元素。以上属于图像边界补全，没有用计时硬锁直行。[重搜](https://github.com/LeviKing98/SmartCar/blob/d443a2dae9dcf2f29031e7da05f1dc87f2bb3c25/ImageProcess.cs#L3732-L3794) · [补线与误判回退](https://github.com/LeviKing98/SmartCar/blob/d443a2dae9dcf2f29031e7da05f1dc87f2bb3c25/ImageProcess.cs#L6023-L6108)

## 小视野还有什么策略？

第十七届百度智慧组的 Python 使用滑窗方向预测。在一个窗口内以最上和最下非零像素的平均横坐标差估计局部方向，与之前方向的余弦小于 0.5（夹角大于约 60°）就丢弃该窗口观测，沿旧方向布置下一窗口。像素不足时也会外推，方向量逐窗衰减。项目作者解释该做法用来跨越十字直角折边，和上一方案可作为两种思路。两种源码均未提供可互相比较的错判率。推论：受实际可见距离约束，应用时可以限制盲区内的最大外推距离，避免在真正急弯中沿旧方向误走；上述约束是建议。[滑窗更新](https://github.com/ming-bot/17th-BaiDu-Wise-Lane-Line-Detection/blob/ae357ce4eee9bd82c23f34c4423c6d60260be1b5/test_cruise.py#L239-L265) · [方向突变门限](https://github.com/ming-bot/17th-BaiDu-Wise-Lane-Line-Detection/blob/ae357ce4eee9bd82c23f34c4423c6d60260be1b5/test_cruise.py#L308-L330) · [作者说明](https://github.com/ming-bot/17th-BaiDu-Wise-Lane-Line-Detection#22-滑动窗口梯度寻线法)
