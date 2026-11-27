# MATLAB / 油门模型拟合

本目录整理油门模型的 MATLAB 实现、Python 拟合脚本、过程说明和结果截图。

## MATLAB CSV 拟合

`fit_throttle_model.m` 使用 MATLAB 基础矩阵运算进行二次最小二乘拟合，不依赖 Curve Fitting Toolbox。输入 CSV 包含 `thrust_g,voltage_v,throttle` 三列，分别表示推力（克）、电压（V）和油门指令值。

```matlab
result = fit_throttle_model('measurements.csv');
```

模型形式与固件 `Weight_To_Throttle()` 的参数顺序一致：

```text
throttle = c0 + cF*F + cV*V + cFF*F^2 + cFV*F*V + cVV*V^2
```

函数返回拟合系数、拟合值、残差、RMSE、MAE、R²、样本数和输入范围，并绘制拟合对照图与残差图。

## Python 拟合资料

- [`throttle_fitting_reference.py`](throttle_fitting_reference.py) 包含电压、推力和油门样本表，使用 NumPy、scikit-learn 与 Matplotlib 拟合二次多项式并绘制三维曲面。
- [`throttle_fitting_notes.txt`](throttle_fitting_notes.txt) 记录样本采集与拟合流程。
- [`throttle_fitting_result.jpg`](throttle_fitting_result.jpg) 为脚本执行结果截图。

Python 示例中的油门从 48 到 1148、每 50 递增；电压点为 10 V 至 12.5 V、间隔 0.5 V。MATLAB 函数使用外部 CSV，支持不同测量数据进行拟合。
