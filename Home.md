Welcome to the **LF-VIO wiki!**  Our wiki is **constantly updated**......

# Camera Model:

For **large FoV** cameras, there are already many models. The **MEI camera model** and the **Scaramuzza camera model** are currently supported in our program.

**Scaramuzza camera model** calibration tool: [**OCamCalib**](https://sites.google.com/site/scarabotix/ocamcalib-omnidirectional-camera-calibration-toolbox-for-matlab)

**MEI camera model** calibration tool：[**Omnidirectional Calibration Toolbox**](https://www.robots.ox.ac.uk/~cmei/Toolbox.html)

...

# Dataset:

**Indoors datasets** are open sourced as follows:

  **ID01, ID06, ID10**: [**Google Drive**](https://drive.google.com/drive/folders/1RdnUtMulDuhWBfAgq_CLp18EgDvTrZ89?usp=sharing)
  
  **ID01~ID10**: [**Baidu Yun**](https://pan.baidu.com/s/1o6TgcDwfcDIFl6n9dzsysA), Code: d7wq 
  
  **IDL01~IDL02**: [**Baidu Yun**](https://pan.baidu.com/s/1FZZkPCdR3odSatULG772og), Code: khw2

# Initialization for Large FoV camera
## * Epipolar geometry problem
### Essential matrix E Acquisition
<img width="926" alt="Ev3" src="https://github.com/flysoaryun/LF-VIO/assets/36565779/008efa5d-a58a-4cbe-a93c-873f0ea4d924">

**Problem formulation:** 

$`\mathbf{x}_2^T\left( \left[\mathbf{t}^{O_2}_{O_1}\right]^\wedge \mathbf{R}^{O_2}_{O_1} \right)\mathbf{x}_1=0`$

$`\mathbf{x}_1=\begin{bmatrix} \alpha_1 \\\beta_1 \\\gamma_1\end{bmatrix},\mathbf{x}_2=\begin{bmatrix} \alpha_2 \\\beta_2 \\\gamma_2\end{bmatrix}`$

$` \mathbf{E}^{O_2}_{O_1}=\left[\mathbf{t}^{O_2}_{O_1}\right]^\wedge \mathbf{R}^{O_2}_{O_1}`$

**Code:** 

```
Eigen::Matrix3d InitialEXRotation::compute_E_21(vector<Eigen::Vector3d> &bearings_1, vector<Eigen::Vector3d> &bearings_2)
```
**Input:** bearings_1 and bearings_2

**Output:** best_E

### Essential matrix E decomposition

**Code:** 

```
int MotionEstimator::recoverPose(Eigen::Matrix3d E, vector<Eigen::Vector3d> _points1, vector<Eigen::Vector3d> _points2, Matrix3d _R, Vector3d _t, vector<uchar> _mask)
```
**Input:** E, _points1, _points2

**Output:** _R, _t, mask(1:inlier 0:outlier)


## * Triangulation problem
## * Perspective-n-Point(PnP) problem
......

# Optimization after initialization for Large FoV camera
* **Visual measurement** residual
* Inertial Measurement Unit(IMU) residual
* Marginalized residual



 <!--# Code documentation-->
