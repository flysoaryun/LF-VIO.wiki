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

let $`\mathbf{E}^{O_2}_{O_1}=\begin{bmatrix}E_{11},E_{12},E_{13}\\E_{21},E_{22},E_{23}\\E_{31},E_{32},E_{33}\end{bmatrix}`$

$`\begin{equation}
    \begin{bmatrix}\alpha_1\alpha_2&\alpha_1\beta_2 &\alpha_1\gamma_2&\beta_1\alpha_2&\beta_1\beta_2&\beta_1\gamma_2&\gamma_1\alpha_2&\gamma_1\beta_2 &\gamma_1\gamma_2\end{bmatrix}\begin{bmatrix}E_{11}\\E_{12}\\E_{13}\\E_{21}\\E_{22}\\E_{23}\\E_{31}\\E_{32}\\E_{33}\\\end{bmatrix}=0.
\end{equation}`$

**One pair of points** corresponds to **one equation**.

Due to the lack of **scale constraints**, at least **eight pairs of points** are required. We use the **SVD method** to solve this problem.

**Code:** 

```
Eigen::Matrix3d InitialEXRotation::compute_E_21(vector<Eigen::Vector3d> &bearings_1, vector<Eigen::Vector3d> &bearings_2)
```
**Input:** bearings_1 and bearings_2

**Output:** best_E

### Essential matrix E decomposition

**Code:** 

```
int MotionEstimator::recoverPose(Eigen::Matrix3d E, vector<Eigen::Vector3d> _points1, vector<Eigen::Vector3d> _points2,
 Matrix3d _R, Vector3d _t, vector<uchar> _mask)
```
**Input:** E, _points1, _points2

**Output:** _R, _t, mask(1:inlier 0:outlier)


## * Triangulation problem
![epipolarv2](https://github.com/flysoaryun/LF-VIO/assets/36565779/d0e51450-fcc5-49c0-95d1-8ba88ceefd0b)

$`\lambda\begin{bmatrix} \alpha \\ \beta \\ \gamma\ \end{bmatrix}=\left[ R|t \right]\begin{bmatrix} x\\y\\z\\1 \end{bmatrix}`$

let $`\textbf{u}=\begin{bmatrix} \alpha \\ \beta \\ \gamma\ \end{bmatrix}`$,$`\textbf{X}=\begin{bmatrix} x\\y\\z\\1 \end{bmatrix}`$

$`\lambda \textbf{u}=\textbf{P}\textbf{X}`$ ,the left and right sides of the formula are cross-multiplied by $`\textbf{u}`$

$`\left[ \textbf{u} \right]_\times\textbf{P}\textbf{X}=0 \Rightarrow \begin{bmatrix} 0&-\gamma &\beta\\ \gamma&0&-\alpha\\-\beta&\alpha&0 \end{bmatrix}\begin{bmatrix}\textbf{P}_1\\\textbf{P}_2\\\textbf{P}_3\end{bmatrix}\textbf{X}=0 `$

$`\left\{\begin{matrix}\left(\beta\textbf{P}_3-\gamma\textbf{P}_2 \right)\textbf{X}=0\\ \left(\gamma\textbf{P}_1-\alpha\textbf{P}_3 \right)\textbf{X}=0\\ \left(\alpha\textbf{P}_2-\gamma\textbf{P}_1 \right)\textbf{X}=0 \end{matrix}\right.`$
Since the first two formulas can lead to the third formula, **a point** has **two equations**.

Therefore, there are **four equation**s in the **two-point triangulation** process, and we use the **SVD method** to solve the three-dimensional coordinates to solve the $`\textbf{A}\textbf{X}=0`$ problem.

**Code:** 

```
void MotionEstimator::triangulatePoint(Eigen::Matrix<double, 3, 4> &Pose0, Eigen::Matrix<double, 3, 4> &Pose1,
                                       const Vector3d &point0, const Vector3d &point1, Vector3d &point_3d)
```
**Input:** Pose0, Pose1, point0, point1

**Output:** point_3d
## * Perspective-n-Point(PnP) problem
......

# Optimization after initialization for Large FoV camera
* **Visual measurement** residual
* Inertial Measurement Unit(IMU) residual
* Marginalized residual



 <!--# Code documentation-->
