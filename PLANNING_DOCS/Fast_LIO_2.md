1
FAST-LIO2: Fast Direct LiDAR-inertial Odometry
Wei Xu∗1, Yixi Cai∗1, Dongjiao He1, Jiarong Lin1, Fu Zhang1
Abstract—This paper presents FAST-LIO2: a fast, robust, essential sensor for robots [9, 10]. Over the last decade,
and versatile LiDAR-inertial odometry framework. Building on LiDARs have been playing an increasingly important role
a highly efficient tightly-coupled iterated Kalman filter, FAST-
in many autonomous robots, such as self-driving cars [11]
LIO2 has two key novelties that allow fast, robust, and accurate
and autonomous UAVs [12, 13]. Recent developments in
LiDAR navigation (and mapping). The first one is directly
registering raw points to the map (and subsequently update LiDAR technologies have enabled the commercialization and
themap,i.e.,mapping)withoutextractingfeatures.Thisenables mass production of more lightweight, cost-effective (in a cost
the exploitation of subtle features in the environment and hence rangesimilartoglobalshuttercameras),andhighperformance
increases the accuracy. The elimination of a hand-engineered
(centimeter accuracy at hundreds of meters measuring range)
feature extraction module also makes it naturally adaptable to
solid-stateLiDARs[14,15],drawingmuchrecentresearchin-
emerging LiDARs of different scanning patterns; The second
main novelty is maintaining a map by an incremental k-d tree terests[16]–[20].Theconsiderablyreducedcost,size,weight,
data structure, ikd-Tree, that enables incremental updates (i.e., and power of these LiDARs hold the potential to benefit a
point insertion, delete) and dynamic re-balancing. Compared broad scope of existing and emerging robotic applications.
withexistingdynamicdatastructures(octree,R∗-tree,nanoflann
40The central requirement for adopting LiDAR-based
k-d tree), ikd-Tree achieves superior overall performance while
SLAM approaches to these widespread applications is to
naturally supports downsampling on the tree. We conduct an
exhaustive benchmark comparison in 19 sequences from a obtain accurate, low-latency state estimation and dense 3D
varietyofopenLiDARdatasets.FAST-LIO2achievesconsistently map with limited onboard computation resources. However,
higher accuracy at a much lower computation load than other efficient and accurate LiDAR odometry and mapping are still
state-of-the-art LiDAR-inertial navigation systems. Various real-
challenging problems: 1) Current LiDAR sensors produce
world experiments on solid-state LiDARs with small FoV are
a large amount of 3D points from hundreds of thousands
also conducted. Overall, FAST-LIO2 is computationally-efficient
(e.g., up to 100 Hz odometry and mapping in large outdoor to millions per second. Processing such a large amount of
environments), robust (e.g., reliable pose estimation in cluttered data in real-time and on limited onboard computing resources
indoor environments with rotation up to 1000 deg/s), versatile requiresahighcomputationefficiencyoftheLiDARodometry
(i.e., applicable to both multi-line spinning and solid-state Li-
methods; 2) To reduce the computation load, features points,
DARs, UAV and handheld platforms, and Intel and ARM-based
suchasedgepointsorplanepoints,areusuallyextractedbased
processors), while still achieving higher accuracy than existing
methods.OurimplementationofthesystemFAST-LIO2,andthe on local smoothness. However, the performance of the feature
data structure ikd-Tree are both open-sourced on
Github2,3.
extraction module is easily influenced by the environment.
For example, in structure-less environments without large
planes or long edges, the feature extraction will lead to few
I. INTRODUCTION feature points. This situation is considerably worsened if the
Building a dense 3-dimension (3D) map of an unknown LiDAR Field of View (FoV) is small, a typical phenomenon
environment in real-time and simultaneously localizing in the ofemergingsolid-stateLiDARs[16].Furthermore,thefeature
map(i.e.,SLAM)iscrucialforautonomousrobotstonavigate extraction also varies from LiDAR to LiDAR, depending on
in the unknown environment safely. The localization provides thescanningpattern(e.g.,spinning,prism-based[15],MEMS-
state feedback for the robot onboard controllers, while the based [14]) and point density. So the adoption of a LiDAR
dense 3D map provides necessary information about the envi- odometry method usually requires much hand-engineering
ronment(i.e.,freespaceandobstacles)fortrajectoryplanning. work; 3) LiDAR points are usually sampled sequentially
Vision-based SLAM [1]–[4] is very accurate in localization whilethesensorundergoescontinuousmotion.Thisprocedure
but maintains only a sparse feature map and suffers from creates significant motion distortion influencing the perfor-
illumination variation and severe motion blur. On the other mance of the odometry and mapping, especially when the
hand,real-timedensemapping[5]–[8]basedonvisualsensors motion is severe. Inertial measurement units (IMUs) could
at high resolution and accuracy with only the robot onboard mitigate this problem but introduces additional states (e.g.,
computation resources is still a grand challenge. bias, extrinsic) to estimate; 4) LiDAR usually has a long
measuring range (e.g., hundreds of meters) but with quite low
Due to the ability to provide direct, dense, active, and
resolutionbetweenscanninglinesinascan.Theresultantpoint
accurate depth measurements of environments, 3D light de-
cloud measurements are sparsely distributed in a large 3D
tection and ranging (LiDAR) sensor has emerged as another
space, necessitating a large and dense map to register these
∗Thesetwoauthorscontributeequallytothiswork. sparse points. Moreover, the map needs to support efficient
1All authors are with Department of Mechanical Engineering, Univer- inquiry for correspondence search while being updated in
sity of Hong Kong. {xuweii,yixicai,hdj65822,jiarong.lin}@connect.hku.hk,
real-time incorporating new measurements. Maintaining such
fuzhang@hku.hk
2https://github.com/hku-mars/FAST LIO a map is a very challenging task and very different from
3https://github.com/hku-mars/ikd-Tree visualmeasurements,whereanimagemeasurementisofhigh

2
resolution, so requiring only a sparse feature map because a II. RELATEDWORKS
feature point in the map can always find correspondence as
A. LiDAR(-Inertial) Odometry
long as it falls in the FoV.
Existing works on 3D LiDAR SLAM typically inherit the
In this work, we address these issues by two key novel LOAM structure proposed in [23]. It consists of three main
techniques: incremental k-d tree and direct points registration. modules: feature extraction, odometry, and mapping. In order
More specifically, our contributions are as follows: 1) We to reduce the computation load, a new LiDAR scan first goes
develop an incremental k-d tree data structure, ikd-Tree, to through feature points (i.e., edge and plane) extraction based
represent a large dense point cloud map efficiently. Besides on the local smoothness. Then the odometry module (scan-to-
efficient nearest neighbor search, the new data structure sup- scan)matchesfeaturepointsfromtwoconsecutivescanstoob-
ports incremental map update (i.e., point insertion, on-tree tainaroughyetreal-time(e.g.,10Hz)LiDARposeodometry.
downsampling, points delete) and dynamic re-balancing at With the odometry, multiple scans are combined into a sweep
minimal computation cost. These features make the ikd-Tree which is then registered and merged to a global map (i.e.,
very suitable for LiDAR odometry and mapping application, mapping).Inthisprocess,themappointsareusedtobuildak-
leadingto100Hzodometryandmappingoncomputationally- dtreewhichenablesaveryefficientk-nearestneighborsearch
constrained platforms such as an Intel i7-based micro-UAV (kNN search). Then, the point cloud registration is achieved
onboard computer and even ARM-based processors. The ikd- bytheIterativeClosestPoint(ICP)[24]–[26]methodwherein
Tree data structure toolbox is open-sourced on Github3. 2) each iteration, several closest points in the map form a plane
Allowed by the increased computation efficiency of ikd-Tree, or edge where a target point belongs to. In order to lower the
wedirectlyregisterrawpointstothemap,whichenablesmore time for k-d tree building, the map points are downsampled
accurate and reliable scan registration even with aggressive at a prescribed resolution. The optimized mapping process is
motion and in very cluttered environments. We term this raw typically performed at a much low rate (1-2Hz).
points-based registration as direct method in analogy to visual Subsequent LiDAR odometry works keep a framework
SLAM [21]. The elimination of a hand-engineered feature similar to LOAM. For example, Lego-LOAM [27] introduces
extraction makes the system naturally applicable to different a ground point segmentation to decrease the computation
LiDARsensors;3)Weintegratethesetwokeytechniquesinto and a loop closure module to reduce the long-term drift.
afulltightly-coupledlidar-inertialodometrysystemFAST-LIO Furthermore, LOAM-Livox [16] adopts the LOAM to an
[22] we recently developed. The system uses an IMU to com- emerging solid-state LiDAR. In order to deal with the small
pensate each point’s motion via a rigorous back-propagation FoV and non-repetitive scanning, where the features points
step and estimates the system’s full state via an on-manifold from two consecutive scans have very few correspondences,
iterated Kalman filter. To further speed up the computation, a the odometry of LOAM-Livox is obtained by directly regis-
new and mathematically equivalent formula of computing the tering a new scan to the global map. Such a direct scan to
Kalman gain is used to reduce the computation complexity map registration increases odometry accuracy at the cost of
to the dimension of the state (as opposed to measurements). increased computation for building a k-d tree of the updated
ThenewsystemistermedasFAST-LIO2andisopen-sourced map points at every step.
at Github2 to benefit the community; 4) We conduct various Incorporating an IMU can considerably increase the accu-
experiments to evaluate the effectiveness of the developed racy and robustness of LiDAR odometry by providing a good
ikd-Tree, the direct point registration, and the overall system. initialposerequiredbyICP.Moreover,thehigh-rateIMUmea-
Experiments on 18 sequences of various sizes show that ikd- surementscaneffectivelycompensateforthemotiondistortion
Tree achieves superior performance against existing dynamic in a LiDAR scan. LION [28] is a loosely-coupled LiDAR
data structures (octree, R∗-tree, nanoflann k-d tree) in the inertialSLAMmethodthatkeepsthescan-to-scanregistration
application of LiDAR odometry and mapping. Exhaustive of LOAM and introduces an observability awareness check
benchmark comparison on 19 sequences from various open into the odometry to lower the point number and hence save
LiDAR datasets shows that FAST-LIO2 achieves consistently the computation. More tightly-coupled LiDAR-inertial fusion
higher accuracy at a much lower computation load than other works [17, 29]–[31] perform odometry in a small size local
state-of-the-art LiDAR-inertial navigation systems. We finally map consisting of a fixed number of recent LiDAR scans (or
show the effectiveness of FAST-LIO2 on challenging real- keyframes).Comparedtoscan-to-scanregistration,thescanto
worlddatacollectedbyemergingsolid-stateLiDARswithvery local map registration is usually more accurate by using more
small FoV, including aggressive motion (e.g., rotation speed recent information. More specifically, LIOM [29] presents
up to 1000 deg/s) and structure-less environments. a tightly-coupled LiDAR inertial fusion method where the
IMU preintegrations are introduced into the odometry. LILI-
The remaining paper is organized as follows: In Section. OM [17] develops a new feature extraction method for non-
II, we discuss relevant research works. We give an overview repetitivescanningLiDARandperformsscanregistrationina
of the complete system pipeline and the details of each smallmapconsistingof20recentLiDARscansfortheodom-
key components in Section. III, IV and V, respectively. The etry.TheodometryofLIO-SAM[30]requiresa9-axisIMUto
benchmark comparison on open datasets are presented in produce attitude measurement as the prior of scan registration
Section. VI and the real-world experiments are reported in within a small local map. LINS [31] introduces a tightly-
Section. VII, followed by conclusions in Section. VIII. coupled iterated Kalman filter and robocentric formula into

3
the LiDARpose optimizationin the odometry. Sincethe local partitioning the data and splitting the space. A well-known
map in the above works is usually small to obtain real-time instance to partition the data is R-tree [37] which clusters the
performance, the odometry drifts quickly, necessitating a low- data into potential overlapped axis-aligned cuboids based on
rate mapping process, such as map refining (LINS [31]), slid- data proximity in space. Various R-trees splits the nodes by
ingwindowjointoptimization(LILI-OM[17]andLIOM[29]) linear, quadratic, and exponential complexities, all supporting
and factor graph smoothing [32] (LIO-SAM [30]). Compared nearest neighbor search and point-wise updating (insertion,
to the above methods, FAST-LIO [22] introduces a formal delete, and re-insertion). Furthermore, R-trees also support
back-propagation that precisely considers the sampling time searchingtargetdatapointsinagivensearchareaorsatisfying
of every single point in a scan and compensates the motion a given condition. Another version of R-trees is R∗-tree
whichoutperformstheoriginalones[38].TheR∗-treehandles
| distortion | via a rigorous | kinematic | model | driven | by IMU |     |     |     |     |     |     |     |     |
| ---------- | -------------- | --------- | ----- | ------ | ------ | --- | --- | --- | --- | --- | --- | --- | --- |
measurements. Furthermore, a new Kalman gain formula is insertionbyminimumoverlapcriteriaandappliesaforcedre-
usedtoreducethecomputationcomplexityfromthedimension insertion principle for the node splitting algorithm.
of the measurements to the dimension of the state. The Octree [39] and k-dimensional tree (k-d tree) [40] are two
new formula is proved to be mathematically equivalent to well-knowntypesofdatastructurestosplitthespaceforkNN
the conventional one but reduces the computation by several search. The octree organizes 3-D point clouds by splitting
orders of magnitude. The considerably increased computation the space equally into eight axis-aligned cubes recursively.
efficiencyallowsadirectandreal-timescantomapregistration The subdivision of a cube stops when the cube is empty,
in odometry and update the map (i.e., mapping) at every step. or a stopping rule (e.g., minimal resolution or minimal point
Thetimelymappingofallrecentscanpointsleadstoincreased number) is met. New points are inserted to leaf nodes on the
odometry accuracy. However, to prevent the growing time of octree while a further subdivision is applied if necessary. The
building a k-d tree of the map, the system can only work in octree supports both kNN search and box-wise search, which
small environments (e.g., hundreds of meters). returns data points in a given axis-aligned cuboid.
FAST-LIO2 builds on FAST-LIO [22] hence inheriting The k-d tree is a binary tree whose nodes represent an
the tightly-coupled fusion framework, especially the back- axis-aligned hyperplane to split the space into two parts. In
propagation resolving motion distortion and fast Kalman gain the standard construction rule, the splitting node is chosen
computationboostingtheefficiency.Tosystematicallyaddress as the median point along the longest dimension to achieve
|             |             |        |            |       |             | a compact | space | division | [41]. | When | considering | the | data |
| ----------- | ----------- | ------ | ---------- | ----- | ----------- | --------- | ----- | -------- | ----- | ---- | ----------- | --- | ---- |
| the growing | computation | issue, | we propose | a new | data struc- |           |       |          |       |      |             |     |      |
ture ikd-Tree which supports incremental map update at every characteristics of low dimensionality and storage on main
step and efficient kNN inquiries. Benefiting from the drasti- memory in mapping, comparative studies show that k-d trees
cally decreased computation load, the odometry is performed achieve the best performance in kNN problem [42, 43].
by directly registering raw LiDAR points to the map, such However,insertingnewpointstoanddeletingoldpointsfrom
|                  |          |     |                |             |     | a k-d tree | deteriorates |     | the tree’s | balance | property; | thus, | re- |
| ---------------- | -------- | --- | -------------- | ----------- | --- | ---------- | ------------ | --- | ---------- | ------- | --------- | ----- | --- |
| that it improves | accuracy |     | and robustness | of odometry | and |            |              |     |            |         |           |       |     |
mapping, especially when a new scan contains no prominent building is required to re-balance the tree. Mapping methods
features (e.g., due to small FoV and/or structure-less environ- using k-d tree libraries, such as ANN [44], libnabo [43] and
ments).Comparedtotheabovetightly-coupledLiDAR-inertial FLANN [45], fully re-build the k-d trees to update the map,
methods, which all use feature points, our method is more which results in considerable computation. Though hardware-
lightweightandachievesincreasedmappingrateandodometry based methods to re-build k-d trees have been thoroughly
accuracy, and eliminates the need for parameter tuning for investigatedin3Dgraphicapplications[46]–[49],theproposed
feature extraction. methods rely heavily on the computational sources which are
The idea of directly registering raw points in our work has usuallylimitedononboardcomputersforroboticapplications.
been explored in LION [28], which is however a loosely- Instead of re-building the tree in full scale, Galperin et al.
|         |                    |     |             |      |              | proposed | a scapegoat |     | k-d tree | where | re-building | is  | applied |
| ------- | ------------------ | --- | ----------- | ---- | ------------ | -------- | ----------- | --- | -------- | ----- | ----------- | --- | ------- |
| coupled | method as reviewed |     | above. This | idea | is also very |          |             |     |          |       |             |     |         |
similartothegeneralized-ICP(G-ICP)proposedin[26],where partially on the unbalanced sub-trees to maintain a loose
a point is registered to a small local plane in the map. This balance property of the entire tree [50]. Another approach
ultimately assumes that the environment is smooth and hence to enable incremental operations is maintaining a set of k-
can be viewed as a plane locally. However, the computation d trees in a logarithmic method similar to [51, 52] and re-
load of generalized-ICP is usually large [33]. Other works building a carefully chosen sub-set. The Bkd-tree maintains a
based on Normal Distribution Transformation (NDT) [34]– k-d tree T 0 with maximal size M in the main memory and
[36] also register raw points, but NDT has lower stability a set of k-d trees T on the external memory where the i-th
i
|          |            |             |         |        |       | tree has                | a size | of 2(i−1)M             | [53]. | When                    | the tree | T is      | full, the |
| -------- | ---------- | ----------- | ------- | ------ | ----- | ----------------------- | ------ | ---------------------- | ----- | ----------------------- | -------- | --------- | --------- |
| compared | to ICP and | may diverge | in some | scenes | [36]. |                         |        |                        |       |                         |          | 0         |           |
|          |            |             |         |        |       | pointsareextractedfromT |        |                        | toT   | andinsertedintothefirst |          |           |           |
|          |            |             |         |        |       |                         |        |                        | 0     | k−1                     |          |           |           |
|          |            |             |         |        |       | empty tree              | T      | . The state-of-the-art |       | implementation          |          | nanoflann |           |
k
| B. Dynamic | Data Structure |     | in Mapping |     |     |          |           |     |             |           |     |                 |     |
| ---------- | -------------- | --- | ---------- | --- | --- | -------- | --------- | --- | ----------- | --------- | --- | --------------- | --- |
|            |                |     |            |     |     | k-d tree | leverages | the | logarithmic | structure |     | for incremental |     |
In order to achieve real-time mapping, a dynamic data updates, whereas lazy labels only mark the deleted points
structure is required to support both incremental updates without removing them from the trees (hence memory) [54].
and kNN search with high efficiency. Generally, the kNN Weproposeadynamicdatastructurebasedonthescapegoat
search problem can be solved by building spatial indices k-dtree[50],namedincrementalk-dtree(ikd-Tree),toachieve
for data points, which can be divided into two categories: real-time mapping. Our ikd-Tree supports point-wise insertion

4
System Overview Odometry Output
Mapping
Point-wise Insert
10-100 Hz Updated New Scan 10-100 Hz
On-Tree Downsampling
IMU Inputs State Estimation Y Map Move?
Forward State Y
Converged?
Propagation Update
Box-wise Delete
N
kNN
LiDAR Inputs
Search
Points Backward Residual ikd-Tree
Accumulation Propagation Computation
Y
Unbalanced? Tree Rebuld
Fig.1. SystemoverviewofFAST-LIO2.
with on-tree downsampling which is a common requirement incorporates the online calibration of LiDAR-IMU extrinsic
in mapping, whereas downsampling must be done outside parameters. Here we briefly explain the essential formulations
before inserting new points into other dynamic data structures and workflow of the filter and refer readers to [22] for more
[38, 39, 54]. When it is required to remove unnecessary details.
points in a given area with regular shapes (e.g., cuboids),
the existing implementations of R-trees and octrees search A. Kinematic Model
the points within the given space and delete them one by We first derive the system model, which consists of a state
one while common k-d trees use a radius search to obtain transition model and a measurement model.
point indices. Compared to such an indirect and inefficient 1) State Transition Model:
method, the ikd-Tree deletes the points in given axis-aligned TakethefirstIMUframe(denotedasI)astheglobalframe
cuboids directly by maintaining range information and lazy (denoted as G) and denote IT = (cid:0)IR , Ip (cid:1) the unknown
L L L
labels. Points labeled as “deleted” are removed during the extrinsic between LiDAR and IMU, the kinematic model is:
re-building process. Furthermore, though incremental updates GR˙ =GR (cid:98)ω −b −n (cid:99) , Gp˙ =Gv ,
are available after applying the partial re-balancing methods I I m ω ω ∧ I I
Gv˙ =GR (a −b −n )+Gg
as the scapegoat k-d tree [50] and nanoflann k-d tree [54], I I m a a
(1)
themappingmethodsusingk-dtreessuffersfromintermittent b˙ =n , b˙ =n ,
ω bω a ba
delay when re-building on a large number of points. In order Gg˙ =0, IR˙ =0, Ip˙ =0
L L
to overcome this, the significant delay in ikd-Tree is avoided
byparallelre-buildingwhilethereal-timeabilityandaccuracy where Gp I , GR I denote the IMU position and attitude in the
in the main thread are guaranteed. global frame, Gg is the gravity vector in the global frame,
a and ω are IMU measurements, n and n denote the
m m a ω
III. SYSTEMOVERVIEW measurement noise of a and ω , b and b are the IMU
m m a ω
The pipeline of FAST-LIO2 is shown in Fig. 1. The se- biases modeled as random walk process driven by n and
ba
quentially sampled LiDAR raw points are first accumulated n ,andthenotation(cid:98)a(cid:99) denotestheskew-symmetriccross
bω ∧
over a period between 10ms (for 100Hz update) and 100ms product matrix of vector a∈R3.
(for 10Hz update). The accumulated point cloud is called a Denote i the index of IMU measurements. Based on the (cid:1)
scan. In order to perform state estimation, points in a new operation defined in [22], the continuous kinematic model (1)
scan are registered to map points (i.e., odometry) maintained can be discretized at the IMU sampling period ∆t [55]:
in a large local map via a tightly-coupled iterated Kalman
x =x (cid:1)(∆tf(x ,u ,w )) (2)
i+1 i i i i
filter framework (big dashed block in red, see Section. IV).
Global map points in the large local map are organized by wherethefunctionf,statex,inputuandnoisew aredefined
an incremental k-d tree structure ikd-Tree (big dashed block as below:
in blue, see Section. V). If the FoV range of current LiDAR M(cid:44)SO(3)×R15×SO(3)×R3; dim(M)=24
crossesthemapborder,thehistoricalpointsinthefurthestmap
x(cid:44)(cid:2)GRT GpT GvT bT bT GgT IRT IpT(cid:3)T ∈M
area to the LiDAR pose will be deleted from ikd-Tree. As a I I I ω a L L
result, the ikd-Tree tracks all map points in a large cube area u(cid:44)(cid:2) ωT aT(cid:3)T , w(cid:44)(cid:2) nT nT nT nT (cid:3)T
m m ω a bω ba
with a certain length (referred to as “map size” in this paper)  ω −b −n 
m ω ω
and is used to compute the residual in the state estimation Gv + 1(cid:0)GR (a −b −n )+Gg (cid:1) ∆t
module.Theoptimizedposefinallyregisterspointsinthenew  I 2 I m a a 
 
scan to the global frame and merges them into the map by  GR (a −b −n )+Gg 
 I m a a 
insertingtotheikd-Treeattherateofodometry(i.e.,mapping). f(x,u,w)=

n
bω


∈R24
 n 
IV. STATEESTIMATION  ba 
 0 
 3×1 
ThestateestimationofFAST-LIO2isatightly-couplediter-  0 
3×1
ated Kalman filter inherited from FAST-LIO [22] but further 0
3×1

5
Correspoding
Plane
anditeratedupdateuponeachLiDARscan,bothstepestimates
the state naturally on the manifold M thus avoiding any re-
normalization. Since the IMU measurements are typically at
a higher frequency than a LiDAR scan (e.g., 200Hz for IMU
u measurementand10Hz ∼100HzforLiDARscans),multiple
propagation steps are usually performed before an update.
: Points in scan
1) Propagation: Assume the optimal state estimate after
: Points in map
fusingthelast(i.e.,k−1-th)LiDARscanisx¯ withcovari-
k−1
ancematrixP¯ .Theforwardpropagationisperformedupon
k−1
Fig.2. Themeasurementmodel. the arrival of an IMU measurement. More specifically, the
state and covariance are propagated following (2) by setting
the process noise w to zero:
i
2) Measurement Model: LiDAR typically samples points
one after another. The resultant points are therefore sampled x =x (cid:1)(∆tf(x ,u ,0)); x =x¯ ,
(cid:98)i+1 (cid:98)i (cid:98)i i (cid:98)0 k−1
(6)
a
m
t
ot
d
i
i
o
f
n
fe
.
r
T
en
o
t
c
p
o
o
rr
s
e
e
c
s
t t
w
hi
h
s
en
in-
t
s
h
c
e
an
L
m
iD
o
A
tio
R
n,
u
w
nd
e
e
e
rg
m
o
p
e
l
s
oy
co
th
n
e
tin
b
u
a
o
c
u
k
s
-
P(cid:98)i+1 =F
x(cid:101)i
P(cid:98)i FT
x(cid:101)i
+F
wi
Q
i
FT
wi
; P(cid:98)0 =P¯
k−1
,
propagationproposedin[22],whichestimatestheLiDARpose whereQ isthecovarianceofthenoisew andthematrixF
i i x(cid:101)i
of each point in the scan with respect to the pose at the scan and F are computed as below (see more abstract derivation
wi
end time based on IMU measurements. The estimated relative in [55] and more concrete derivation in [22]):
poseenablesustoprojectallpointstothescanend-timebased
F = ∂(xi+1 (cid:12)x(cid:98)i+1)|
ontheexactsamplingtimeofeachindividualpointinthescan. x(cid:101)i ∂x(cid:101)i
(cid:12)
x(cid:101)i=0, wi=0
(7)
As a result, points in the scan can be viewed as all sampled F = ∂(xi+1 (cid:12)x(cid:98)i+1)(cid:12)
simultaneously at the scan end-time. wi ∂wi (cid:12) x(cid:101)i=0, wi=0
Denote k the index of LiDAR scans and {Lp ,j =
j The forward propagation continues until reaching the end
1,··· ,m} the points in the k-th scan which are sampled at
time of a new (i.e., k-th) scan where the propagated state and
the local LiDAR coordinate frame L at the scan end-time.
covariance are denoted as x
(cid:98)k
,P(cid:98)k .
Due to the LiDAR measurement noise, each measured point
2) Residual Computation: Assume the estimate of state
Lp istypicallycontaminatedbyanoiseLn consistingofthe
j j x at the current iterate update (see Section. IV-B3) is xκ,
ranging and beam-directing noise. Removing this noise leads
k (cid:98)k
when κ = 0 (i.e., before the first iteration), xκ = x ,
tothetruepointlocationinthelocalLiDARcoordinateframe
(cid:98)k (cid:98)k
the predicted state from the propagation in (6). Then, we
Lpgt:
j project each measured LiDAR point Lp to the global frame
j
Lpgt =Lp +Ln . (3)
Gp
(cid:98)j
= GT(cid:98) κ
Ik
IT(cid:98) κ
Lk
Lp
j
and search its nearest 5 points in
j j j the map represented by ikd-Tree (see Section. V-A). The
This true point, after projecting to the global frame using found nearest neighbouring points are then used to fit a local
the corresponding LiDAR pose GT Ik = (cid:0)GR Ik , Gp Ik (cid:1) and small plane patch with normal vector Gu j and centroid Gq j
extrinsic IT , should lie exactly on a local small plane patch that were used in the measurement model (see (4) and (5)).
L
in the map, i.e., Moreover, approximating the measurement equation (5) by its
first order approximation made at xκ leads to
0=GuT j (cid:0)GT Ik IT L (cid:0)Lp j +Ln j (cid:1) −Gq j (cid:1) (4) 0=h (cid:0) x ,Ln (cid:1) (cid:39)h (xκ (cid:98) , k 0)+Hκxκ+v
j k j j (cid:98)k j(cid:101)k j
(8)
where Gu is the normal vector of the corresponding plane =zκ+Hκxκ+v
j j j(cid:101)k j
and Gq is a point lying on the plane (see Fig. 2). It should
s b t e ate no v t e e c j d to t r h x at k . th T e he G m T e I a k su a r n e d me I n T t L co k n a tr r i e bu a t l e l d c b o y nt t a h i e n j ed -th in po t i h n e t w is h t e h r e e J x (cid:101) a κ k co = bin x k m (cid:12) atr x (cid:98) ix κ k o (o f r h e j q (cid:0) u x (cid:98) iv κ k a (cid:1) len x (cid:101) t κ k ly ,L x n k j (cid:1) = w x (cid:98) i κ k th (cid:1) re x (cid:101) s κ k pe ), ct H t κ j o
measurement Lp j can therefore be summarized from (4) to a x (cid:101) κ k , evaluated at zero, v j ∈ N(0,R j ) is due to the raw
more compact form as below: measurement noise Ln j , and zκ j is called the residual:
0=h
j
(cid:0) x
k
,Lp
j
+Ln
j
(cid:1) , (5) zκ
j
=h
j
(x
(cid:98)
κ
k
,0)=uT
j
(cid:16) GT(cid:98) κ
Ik
IT(cid:98) κ
Lk
Lp
j
−Gq
j
(cid:17) (9)
which defines an implicit measurement model for the state
3) IteratedUpdate: Thepropagatedstatex andcovariance
(cid:98)k
vector x .
k P(cid:98)k from Section. IV-B1 impose a prior Gaussian distribution
fortheunknownstatex
k
.Morespecifically,P(cid:98)k representsthe
B. Iterated Kalman Filter covariance of the following error state:
Based on the state model (2) and measurement model (5) x (cid:12)x =(xκ(cid:1)xκ)(cid:12)x =xκ(cid:12)x +Jκxκ
k (cid:98)k (cid:98)k (cid:101)k (cid:98)k (cid:98)k (cid:98)k (cid:101)k
formulatedonmanifoldM(cid:44)SO(3)×R15×SO(3)×R3,we (10)
∼N(0,P(cid:98)k )
employaniteratedKalmanfilterdirectlyoperatingontheman-
ifold M following the procedures in [55] and [22]. It consists where Jκ is the partial differentiation of (xκ(cid:1)xκ)(cid:12)x with
(cid:98)k (cid:101)k (cid:98)k
of two key steps: propagation upon each IMU measurement respect to xκ evaluated at zero:
(cid:101)k

6
 A (cid:0) δGθ (cid:1)−T 0 0 0 
Ik 3×15 3×3 3×3 Algorithm 1: State Estimation
Jκ=    0 0 0 1 3 5 × × 3 3 I 0 0 1 3 5 × × 1 1 5 5 A (cid:0) δ 0 0 I 3 θ × L 3 k (cid:1)−T 0 0 I 3 3 × × 3 3    (11) Input : L L i a D st A o R ut r p a u w t x¯ p k o − in 1 ts an in d c P¯ ur k r − e 1 n ; t scan;
3×3 3×15 3×3 3×3
IMU inputs (a , ω ) during current scan.
m m
whereA(·)−1 isdefinedin[22,55],δGθ Ik =GR(cid:98) κ Ik (cid:12)GR(cid:98)Ik and 1 Forward propagation to obtain state prediction x (cid:98)k and
δ ro Iθ ta L ti k on = al IR e (cid:98) x κ L tr k in (cid:12) s I ic R(cid:98) , L re k sp is e t c h ti e ve e l r y ro . r F s o t r ate th s e of fi I r M st U it ’ e s ra a t t i t o it n u , de x (cid:98) κ k an = d 2 B i a ts ck c w ov a a rd ria p n r c o e pa P(cid:98) ga k ti v o i n a t ( o 6) c ; ompensate motion [22];
x (cid:98)k , then Jκ=I. 3 κ=−1, x (cid:98) κ k =0 =x (cid:98)k ;
Besides the prior distribution, we also have a distribution 4 repeat
of the state due to the measurement (8): 5 κ=κ+1;
−v =zκ+Hκxκ ∼N(0,R ) (12) 6 Compute Jκ via (11) and P=(Jκ)−1P(cid:98)k (Jκ)−T;
j j j(cid:101)k j 7 Compute residual zκ j and Jacobin Hκ j via (8) (9);
Combining the prior distribution in (10) with the measure- 8 Compute the state update x (cid:98) κ k +1 via (14);
ment model from (12) yields the posteriori distribution of the 9 until (cid:107)x (cid:98) κ k +1(cid:12)x (cid:98) κ k (cid:107)<(cid:15);
state x k equivalently represented by x (cid:101) κ k and its maximum a- 10 x¯ k =x (cid:98) κ k +1; P¯ k =(I−KH)P;
posteriori estimate (MAP): 11 Obtain the transformed LiDAR points {Gp¯ j } via (16).
(cid:16) (cid:88)m (cid:17) Output: Current optimal estimate x¯ and P¯ ;
m x(cid:101) i κ
k
n (cid:107)x k (cid:12)x (cid:98)k (cid:107)2 P(cid:98)k + j=1 (cid:107)zκ j +Hκ j x (cid:101) κ k (cid:107)2 Rj (13) The transformed LiDAR po k ints {Gp¯ k j }.
where (cid:107)x(cid:107)2 =xTM−1x. This MAP problem can be solved
M
by iterated Kalman filter as below (to simplify the notation,
let H = [HκT ,··· ,HκT ]T, R = diag(R ,···R ),P =
1 m 1 m
(cid:104) (cid:105)T
(Jκ)−1P(cid:98)k (Jκ)−T, and zκ
k
= zκ
1
T ,··· ,zκ
m
T ):
L
K= (cid:0) HTR−1H+P−1(cid:1)−1 HTR−1,
(14)
xκ+1 =xκ(cid:1)(cid:0) −Kzκ−(I−KH)(Jκ)−1(xκ(cid:12)x ) (cid:1) . r
(cid:98)k (cid:98)k k (cid:98)k (cid:98)k
Notice that the Kalman gain K computation needs to invert
a matrix of the state dimension instead of the measurement r r
dimension used in previous works.
The above process repeats until convergence (i.e., (cid:107)xκ+1(cid:12)
(cid:98)k
xκ(cid:107)<(cid:15)). After convergence, the optimal state and covariance
(cid:98)k
estimates are: (a) Initial map (b) Moving the map
x¯ =xκ+1, P¯ =(I−KH)P (15)
k (cid:98)k k Fig. 3. 2D demonstration of map region management. In (a), the blue
rectangleistheinitialmapregionwithlengthL.Theredcircleistheinitial
With the state update x¯
k
, each LiDAR point (Lp
j
) in the detectionareacenteredattheinitialLiDARpositionp0.In(b),thedetection
k-th scan is then transformed to the global frame via:
area(dashedredcircle)movestoanewpositionp(cid:48)(circlewithsolidredline)
where the map boundaries are touched. The map region is moved to a new
Gp¯ =GT¯ IT¯ Lp ; j =1,··· ,m. (16) position (green rectangle) by distance d. The points in the subtraction area
j Ik Lk j (orangearea)areremovedfromthemap(i.e.,ikd-Tree).
ThetransformedLiDARpoints{Gp¯ }areinsertedtothemap
j
represented by ikd-Tree (see Section. V). Our state estimation
is summarized in Algorithm 1.
on the ikd-Tree. A 2D demonstration is shown in Fig. 3. The
V. MAPPING map region is initialized as a cube with length L, which is
centered at the initial LiDAR position p . The detection area
In this section, we describe how to incrementally maintain 0
of LiDAR is assumed to be a detection ball centered at the
amap(i.e.,insertionanddelete)andperformk-nearestsearch
LiDAR current position obtained from (15). The radius of the
on it by ikd-Tree. In order to prove the time efficiency of ikd-
detectionballisassumedtober =γRwhereRistheLiDAR
Tree theoretically, a complete analysis of time complexity is
FoVrange,andγisarelaxationparameterlargerthan1.When
provided.
theLiDARmovestoanewpositionp(cid:48)wherethedetectionball
touches the boundaries of the map, the map region is moved
A. Map Management
in a direction that increases the distance between the LiDAR
The map points are organized into an ikd-Tree, which detection area and the touching boundaries. The distance that
dynamically grows by merging a new scan of point cloud the map region moves is set to a constant d=(γ−1)R. All
at the odometry rate. To prevent the size of the map from pointsinthesubtractionareabetweenthenewmapregionand
going unbound, only map points in a large local region of the old one will be deleted from the ikd-Tree by a box-wise
length L around the LiDAR current position are maintained delete operation detailed in V-C.

7
B. Tree Structure and Construction TABLEI
ATTRIBUTESINITIALIZATIONOFANEWTREENODETOINSERT
1) Data Structure: The ikd-Tree is a binary search tree.
The attributes of a tree node in ikd-Tree is presented in Data
Attribute Value Attribute Value
Structure. Different from many existing implementations of
k-d trees which store a “bucket” of points only on leaf nodes point p axis1 (father.axis+1)modk
[43]–[45, 53, 54], our ikd-Tree stores points on both leaf leftchild NULL rightchild NULL
nodes and internal nodes to better support dynamic point
treesize 1 invalidnum 0
insertion and tree re-balancing. Such storing mode has also
deleted false treedeleted false
shown to be more efficient in kNN search when a single
range2 [p,p]
k-d tree is used [41], which is the case of our ikd-Tree.
Since a point corresponds to a single node on the ikd-Tree,
1Theaxisisinitializedusingthedivisionaxisofitsfathernode.
2The cuboid is initialized by setting minimal and maximal vertices as
we will use points and nodes interchangeably. The point
thepointtoinsert.
information (e.g., point coordinates, intensity) are stored in
point. The attributes leftchild and rightchild are
pointers to its left and right child node, respectively. The cases, the point insertion is further integrated with on-tree
division axis to split the space is recorded in axis. The downsampling, which maintains the map at a pre-determined
number of tree nodes, including both valid and invalid nodes, resolution. In this paper, we only explain the point-wise
of the (sub-)tree rooted at the current node is maintained insertion and box-wise delete as they are required by the map
in attribute treesize. When points are removed from the management of FAST-LIO2. Readers can refer to our open-
map, the nodes are not deleted from the tree immediately, but source full implementation of ikd-Tree at Github repository3
only setting the boolean variable deleted to be true (see and technical documents contained therein for more details.
Section. V-C2 for details). If the entire (sub-)tree rooted at
1) Point Insertion with On-tree Downsampling: In consid-
the current node is removed, treedeleted is set to true.
eration of robotic applications, our ikd-Tree supports simulta-
The number of points deleted from the (sub-)tree is summed
neous point insertion and map downsampling. The algorithm
up into attribute invalidnum. The attribute range records is detailed in Algorithm 2. For a given point p in {Gp¯ }
j
the range information of the points on the (sub-)tree, which is
from the state estimation module (see Algorithm 1) and
interpreted as a circumscribed axis-aligned cuboid containing
downsample resolution l, the algorithm partitions the space
all the points. The circumscribed cuboid is represented by its
evenly into cubes of length l, then the cube C that contains
D
two diagonal vertices with minimal and maximal coordinates
the point p is found (Line 2). The algorithm only keeps the
on each dimension, respectively.
pointthatisnearesttothecenterp ofC (Line3).This
center D
is achieved by firstly searching all points contained in C
D
Data Structure: Tree node structure on the k-d tree and stores them in a point array V together
1 Struct TreeNode: with the new point p (Line 4-5). The nearest point p nearest
2 PointType point; is obtained by comparing the distances of each point in V
3 TreeNode * leftchild, * rightchild; to the center p center (Line 6). Then existing points in C D
4 int axis; are deleted (Line 7), after which the nearest point p nearest
5 int treesize, invalidnum; is inserted into the k-d tree (Line 8). The implementation of
6 bool deleted, treedeleted; box-wisesearchissimilartothebox-wisedeleteasintroduced
7 CuboidVertices range; in Section. V-C2.
8 end The point insertion (Line 11-24) on the ikd-Tree is imple-
mented recursively. The algorithm searches down from the
root node until an empty node is found to append a new
2) Construction: Building the ikd-Tree is similar to build-
node (Line 12-14). The attributes of the new leaf node are
ing a static k-d tree in [40]. The ikd-Tree splits the space at
initialized as Table I. At each non-empty node, the new point
themedianpointalongthelongestdimensionrecursivelyuntil
is compared with the point stored on the tree node along the
thereisonlyonepointinthesubspace.TheattributesinData
division axis for further recursion (Line 15-20). The attributes
Structure are initialized during the construction, including
(e.g., treesize, range) of those visited nodes are updated
calculating the tree size and range information of (sub-)trees.
with the latest information (Line 21) as introduced in Section.
V-C3. A balance criterion is checked and maintained for sub-
C. Incremental Updates trees updated with the new point to keep the balance property
The incremental updates on ikd-Tree refer to incremental of ikd-Tree (Line 22) as detailed in Section. V-D.
operations followed by dynamic re-balancing detailed in Sec- 2) Box-wiseDeleteusingLazyLabels: Inthedeleteopera-
tion. V-D. Two types of incremental operations are supported: tion,weusealazydeletestrategy.Thatis,thepointsarenotre-
point-wiseoperationsandbox-wiseoperations.Thepoint-wise movedfromthetreeimmediatelybutonlylabeledas“deleted”
operations insert, delete or re-insert a single point to/from bysettingtheattributedeletedtotrue(seeDataStructure,
the k-d tree, while the box-wise operations insert, delete or Line 6). If all nodes on the sub-tree rooted at node T have
re-insert all points in a given axis-aligned cuboid. In both been deleted, the attribute treedeleted of T is set to true.

8
Algorithm 2: Point Insertion with On-tree Downsam- Algorithm 3: Box-wise Delete
pling Input : Operation Cuboid C ,
O
Input: Downsample Resolution l, k-d Tree Node T,
New Point to Insert p, Switch of Parallelly Re-building SW
Switch of Parallelly Re-building SW 1 Function BoxwiseDelete(T,C O ,SW)
1 Algorithm Start 2 C T ←T.range;
2 C D ← FindCube(l,p) 3 if C T ∩C O =∅ then return;
3 p center ← Center(C D ); 4 if C T (cid:106)C O then
4 V ← BoxwiseSearch(RootNode,C D ); 5 T.treedelete, T.delete ← true;
5 V.push(p); 6 T.invalidnum = T.treesize;
6 p nearest ← FindNearest (V,p center ); 7 else
7 BoxwiseDelete(RootNode,C D ) 8 p← T.point;
8 Insert(RootNode,p nearest ,NULL,SW); 9 if p⊂C O then T.treedelete = true;
9 Algorithm End 10 BoxwiseDelete(T.leftchild,C O ,SW);
10 11 BoxwiseDelete(T.rightchild,C O ,SW);
11 Function Insert(T, p, father,SW) 12 AttributeUpdate(T);
12 if T is empty then 13 Rebalance(T,SW);
13 Initialize(T,p,father); 14 end
14 else 15 End Function
15 ax ← T.axis;
16 if p[ax]< T.point[ax] then
17 Insert(T.leftchild,p,T,SW); tion calculates the attributes treesize and invalidnum
18 else by summarizing the corresponding attributes on its two
19 Insert(T.rightchild,p,T,SW); child nodes and the point information on itself; the attribute
20 end range is determined by merging the range information of
21 AttributeUpdate(T); the two child nodes and the point information stored on it;
22 Rebalance(T,SW); treedeletedissettrueifthetreedeletedofbothchild
23 end nodes are true and the node itself is deleted.
24 End Function
D. Re-balancing
The ikd-Tree actively monitors the balance property after
Therefore the attributes deleted and treedeleted are
each incremental operation and dynamically re-balances itself
calledlazylabels.Pointslabeledas“deleted”willberemoved
by re-building only the relevant sub-trees.
from the tree during a re-building process (see Section. V-D).
1) Balancing Criterion: The balancing criterion is com-
Box-wise delete is implemented utilizing the range infor-
posed of two sub-criterions: α-balanced criterion and α-
mation in attribute range and the lazy labels on the tree
deleted criterion. Suppose a sub-tree of the ikd-Tree is rooted
nodes.AsmentionedinV-B,theattributerangeisrepresented
at T. The sub-tree is α-balanced if and only if it satisfies the
by a circumscribed cuboid C . The pseudo-code is shown in
T following condition:
Algorithm 3. Given the cuboid of points C to be deleted
O (cid:16) (cid:17)
from a (sub-)tree rooted at T, the algorithm searches down S(T.leftchild)<α S(T)−1
bal
the tree recursively and compares the circumscribed cuboid (cid:16) (cid:17) (17)
C T with the given cuboid C O . If there is no intersection S(T.rightchild)<α bal S(T)−1
between C and C , the recursion returns directly without
T O where α ∈ (0.5,1) and S(T) is the treesize attribute
bal
updating the tree (Line 2). If the circumscribed cuboid C is
T of the node T.
fully contained in the given cuboid C , the box-wise delete
O The α-deleted criterion of a sub-tree rooted at T is
set attributes deleted and treedeleted to true (Line
I(T)<α S(T) (18)
5). As all points on the (sub-)tree are deleted, the attribute del
invalidnum is equal to the treesize (Line 6). For the where α ∈ (0,1) and I(T) denotes the number of invalid
del
condition that C T intersects but not contained in C O , the nodesonthesub-tree(i.e.,theattributeinvalidnumofnode
currentpointpisfirstlydeletedfromthetreeifitiscontained T).
in C O (Line 9), after which the algorithm looks into the child If a sub-tree of the ikd-Tree meets both criteria, the sub-
nodes recursively (Line 10-11). The attribute update of the treeisbalanced.Theentiretreeisbalancedifallsub-treesare
current node T and the balance maintenance is applied after balanced.Violationofeithercriterionwilltriggerare-building
the box-wise delete operation (Line 12-13). process to re-balance that sub-tree: the α-balanced criterion
3) Attribute Update: After each incremental operation, maintains the tree’s maximum height. It can be easily proved
attributes of the visited nodes are updated with the latest thatthemaximumheightofanα-balancedtreeislog (n)
1/αbal
information using function AttributeUpdate. The func- wherenisthetreesize;theα-deletedcriterionensuresinvalid

9
|     |     |     |     |     |     |     |     | Algorithm |     | 4: Rebuild | (sub-) | tree        | for re-balancing |              |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --------- | --- | ---------- | ------ | ----------- | ---------------- | ------------ | --- |
|     |     |     |     |     |     |     |     | Input:    |     | Root node  | T of   | (sub-) tree | T for            | re-building, |     |
SW
|     |     |     |     |     |     |     |     |            |                        | Re-build        | Switch |     |      |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ---------- | ---------------------- | --------------- | ------ | --- | ---- | --- | --- |
|     |     |     |     |     |     |     |     | 1 Function |                        | Rebalance(T,SW) |        |     |      |     |     |
|     |     |     |     |     |     |     |     |            | if ViolateCriterion(T) |                 |        |     | then |     |     |
2
|     |     |     |     |     |     |     |     | 3   |     | if T.treesize |     | <N  | or Not | SW then |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ------------- | --- | --- | ------ | ------- | --- |
max
Rebuild(T)
4
|     |     |     |     |     |     |     |     | 5   |     | else |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ---- | --- | --- | --- | --- | --- |
Fig.4. Re-buildinganunbalancedsub-tree
|     |     |     |     |     |     |     |     | 6   |     | ThreadSpawn(ParRebuild,T) |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | ------------------------- | --- | --- | --- | --- | --- |
end
7
| nodes(i.e.,labeledas“deleted”) |     |     |     | onthesub-treesareremoved |     |     |     |     |     |     |     |     |     |     |     |
| ------------------------------ | --- | --- | --- | ------------------------ | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
8 end
| to reduce | tree | size. Reducing |     | the height |     | and size | of the k-d | End | Function |     |     |     |     |     |     |
| --------- | ---- | -------------- | --- | ---------- | --- | -------- | ---------- | --- | -------- | --- | --- | --- | --- | --- | --- |
9
treeallowshighlyefficientincrementaloperationsandqueries
10
in the future.
|     |     |     |     |     |     |     |     | 11 Function |     | ParRebuild(T) |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | ----------- | --- | ------------- | --- | --- | --- | --- | --- |
2) Re-build & Parallel Re-build: Assuming re-building is LockUpdates(T);
12
| triggered | on a | subtree | T (see | Fig. | 4), the | sub-tree | is firstly |     |     |     |     |     |     |     |     |
| --------- | ---- | ------- | ------ | ---- | ------- | -------- | ---------- | --- | --- | --- | --- | --- | --- | --- | --- |
13 V ←Flatten(T);
flattenedintoapointstoragearrayV.Thetreenodeslabeledas Unlock(T);
14
“deleted” are discarded during the flattening. A new perfectly T(cid:48) ←Build(V);
15
| balanced | k-d tree | is then | built | with | all points | in V | as Section. |     |         |     |                    |     |     |     |     |
| -------- | -------- | ------- | ----- | ---- | ---------- | ---- | ----------- | --- | ------- | --- | ------------------ | --- | --- | --- | --- |
|          |          |         |       |      |            |      |             | 16  | foreach | op  | in OperationLogger |     |     | do  |     |
V-B. When re-building a large sub-tree on the ikd-Tree, a IncrementalUpdates(T(cid:48),op,false)
17
| considerable | delay | could | occur | and | undermine |     | the real-time |     |     |     |     |     |     |     |     |
| ------------ | ----- | ----- | ----- | --- | --------- | --- | ------------- | --- | --- | --- | --- | --- | --- | --- | --- |
18 end
performanceofFAST-LIO2.Topreservehighreal-timeability, 19 T ←T;
temp
we design a double-thread re-building method. Instead of LockAll(T);
20
| simply re-building |     | in  | the second | thread, | our | proposed | method |     | ←T(cid:48); |     |     |     |     |     |     |
| ------------------ | --- | --- | ---------- | ------- | --- | -------- | ------ | --- | ----------- | --- | --- | --- | --- | --- | --- |
21 T
avoids information loss and memory conflicts in both threads Unlock(T);
22
by an operation logger, thus retaining full accuracy on k- Free(T );
|         |          |        |        |        |     |     |     | 23  |     | temp |     |     |     |     |     |
| ------- | -------- | ------ | ------ | ------ | --- | --- | --- | --- | --- | ---- | --- | --- | --- | --- | --- |
| nearest | neighbor | search | at all | times. |     |     |     |     |     |      |     |     |     |     |     |
24 End Function
| There-buildingmethodispresentedinAlgorithm |           |     |           |     |          |             | 4.When |     |     |     |     |     |     |     |     |
| ------------------------------------------ | --------- | --- | --------- | --- | -------- | ----------- | ------ | --- | --- | --- | --- | --- | --- | --- | --- |
| the balance                                | criterion | is  | violated, | the | sub-tree | is re-built | in the |     |     |     |     |     |     |     |     |
mainthreadwhenitstreesizeissmallerthanapredetermined
|         |              |     |     |          |             |     |            | without | any | interruption, |     | albeit at | a lower | efficiency | due to |
| ------- | ------------ | --- | --- | -------- | ----------- | --- | ---------- | ------- | --- | ------------- | --- | --------- | ------- | ---------- | ------ |
| value N | ; Otherwise, |     | the | sub-tree | is re-built | in  | the second |         |     |               |     |           |         |            |        |
max the temporarily unbalanced k-d tree structure. We should note
| thread. | The re-building |     | algorithm |     | on the | second | thread | is  |     |     |     |     |     |     |     |
| ------- | --------------- | --- | --------- | --- | ------ | ------ | ------ | --- | --- | --- | --- | --- | --- | --- | --- |
LockUpdates
|          |          |             |     |     |        |              |        | that |     |     | does | not block | queries, | which | can be |
| -------- | -------- | ----------- | --- | --- | ------ | ------------ | ------ | ---- | --- | --- | ---- | --------- | -------- | ----- | ------ |
| shown in | function | ParRebuild. |     |     | Denote | the sub-tree | to re- |      |     |     |      |           |          |       |        |
conductedparallellyinthemainthread.Incontrast,LockAll
| build in | the second | thread | as  | T and | its root | node | as T. The |     |     |     |     |     |     |     |     |
| -------- | ---------- | ------ | --- | ----- | -------- | ---- | --------- | --- | --- | --- | --- | --- | --- | --- | --- |
blocksallaccess,includingqueries,butitfinishesveryquickly
| second    | thread | will lock | all     | incremental |     | updates       | (i.e., point |        |      |                   |     |          |        |         |        |
| --------- | ------ | --------- | ------- | ----------- | --- | ------------- | ------------ | ------ | ---- | ----------------- | --- | -------- | ------ | ------- | ------ |
|           |        |           |         |             |     |               |              | (i.e., | only | one instruction), |     | allowing | timely | queries | in the |
| insertion | and    | delete)   | but not | queries     | on  | this sub-tree | (Line        |        |      |                   |     |          |        |         |        |
mainthread.ThefunctionLockUpdatesandLockAllare
12).Thenthesecondthreadcopiesallvalidpointscontainedin
|                 |          |                  |           |      |                            |                 |        | implemented  |     | by mutual | exclusion |     | (mutex). |     |     |
| --------------- | -------- | ---------------- | --------- | ---- | -------------------------- | --------------- | ------ | ------------ | --- | --------- | --------- | --- | -------- | --- | --- |
| thesub-treeT    |          | intoapointarrayV |           |      | (i.e.,flatten)whileleaving |                 |        |              |     |           |           |     |          |     |     |
| the original    | sub-tree |                  | unchanged | for  | possible                   | queries         | during |              |     |           |           |     |          |     |     |
|                 |          |                  |           |      |                            |                 |        | E. K-Nearest |     | Neighbor  | Search    |     |          |     |     |
| the re-building |          | process          | (Line     | 13). | After                      | the flattening, | the    |              |     |           |           |     |          |     |     |
originalsub-treeisunlockedforthemainthreadtotakefurther Though being similar to existing implementations in those
requests of incremental updates (Line 14). These requests well-known k-d tree libraries [43]–[45], the nearest search
will be simultaneously recorded in a queue named operation algorithm is thoroughly optimized on the ikd-Tree. The range
logger. Once the second thread completes building a new information on the tree nodes is well utilized to speed up
|     |     | T(cid:48) |     |     |     | V   |     |     |     |     |     |     |     |     |     |
| --- | --- | --------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
balanced k-d tree from the point array (Line 15), the ournearestneighborsearchusinga“bounds-overlap-ball”test
recorded update requests will be performed again on T(cid:48) by detailed in [41]. A priority queue q is maintained to store the
function IncrementalUpdates (Line 16-18). Note that k-nearest neighbors so far encountered and their distance to
the parallel re-building switch is set to false as it is already the target point. When recursively searching down the tree
inthesecondthread.Afterallpendingrequestsareprocessed, from its root node, the minimal distance d from the target
min
the point information on the original sub-tree T is completely point to the cuboid C of the tree node is calculated firstly.
T
T(cid:48)
the same as that on the new sub-tree except that the new If the minimal distance d is no smaller than the maximal
min
sub-tree is more balanced than the original one in the tree distance in q, there is no need to process the node and its
structure. The algorithm locks the node T from incremental offspring nodes. Furthermore, in FAST-LIO2 (and many other
updates and queries and replaces it with the new one T(cid:48) LiDAR odometry), only when the neighbor points are within
(Line 20-22). Finally, the algorithm frees the memory of the a given threshold around the target point would be viewed as
original sub-tree (Line 23). This design ensures that during inliers and hence used in the state estimation, this naturally
the re-building process in the second thread, the mapping provides a maximal search distance for a ranged search of k-
process in the main thread proceeds still at the odometry rate nearestneighbors[43].Ineithercase,therangedsearchprunes

10
the algorithm by comparing d with the maximal distance, Themaximumheightoftheikd-Treecanbeeasilyprovedto
min
thus reducing the amount of backtracking to improve the time be log (n) from Eq. (17) while that of a static k-d tree is
1/αbal
performance. It should be noted that our ikd-Tree supports log n. Hence the lemma is directly obtained from [40] where
2
multi-thread k-nearest neighbor search for parallel computing thetimecomplexityofpointinsertiononak-dtreewasproved
architectures. to be O(logn). Summarizing the time complexity of both
downsample and insertion concludes that the time complexity
of insertion with on-tree downsampling is O(logn). (cid:4)
F. Time Complexity Analysis
The time complexity of ikd-Tree breaks into the time for 2) Re-build: The time complexity for re-building falls into
incremental operations (insertion and delete), re-building, and twotypes:single-threadre-buildingandparalleldouble-thread
k-nearest neighbor search. Note that all analyses are provided re-building.Intheformercase,there-buildingisperformedby
under the assumption of low dimensions (e.g., three dimen- themainthreadrecursively.Eachleveltakesthetimeofsorting
sions in FAST-LIO2). (i.e., O(n)) and the total time over logn levels is O(nlogn)
1) IncrementalOperations: Sincetheinsertionwithon-tree [40] when the dimension k is low. For parallel re-building,
downsampling relies on box-wise delete and box-wise search, the time consumed in the main thread is only flattening
thebox-wiseoperationsarediscussedfirst.Supposendenotes (which suspends the main thread from further incremental
the tree size of the ikd-Tree, the time complexity of box-wise updates, Algorithm 4, Line 12-14) and tree update (which
operations on the ikd-Tree is: takes constant time O(1), Algorithm 4, Line 20-22) but not
building (which is performed in parallel by the second thread,
Lemma 1. Suppose points on the ikd-Tree are in 3-d space
Algorithm 4, Line 15-18), leading to time complexity of
S ×S ×S andtheoperationcuboidisC =L ×L ×L .
x y z D x y z O(n) (viewed from the main thread). In summary, the time
The time complexity of box-wise delete and search of Algo-
complexity of re-building the ikd-Tree is O(n) for double-
rithm 3 with cuboid C is
D thread parallel re-building and O(nlogn) for single-thread
 2
 O
O
(
(
l
n
o
1
g
−
n
a−
)
b−c)
i
i
f
f
∆
∆
m
m
i
a
n
x
(cid:62)
(cid:54)
α
1
(
−
3
)
α
(*
(
)
3
1
)(**) t
r
h
e-
e
3
b
)
i
u
k
i
d
K
ld
-
-
T
i
N
n
r
g
e
e
e
.
ar
i
e
s
st
m
N
a
e
in
ig
ta
h
i
b
n
o
e
r
d
S
n
e
o
ar
l
c
a
h
rg
:
e
A
r
s
th
t
a
h
n
e
l
m
og
a
1
x
/
i
α
m
b
u
al
m
(n
h
)
e
,
i
w
gh
h
t
e
o
re
f
O(H(n))= O(nα( 3 1)−∆min−∆med) if (*) and (**) fail and n is the tree size, the time complexity to search down from
O(nα(
3 2)−∆min)
∆
oth
m
e
e
r
d
w
<
ise
α
.
(
1
3
)−α(
2
3
)
k
p
ro
r
-
o
o
n
p
t
ea
o
to
r
r
e
t
l
i
s
e
o
t
a
n
n
f
a
e
l
n
i
o
g
to
d
h
e
b
a
s
or
i
c
s
s
o
o
O
n
n
s
(
t
l
a
t
o
h
n
g
e
t
n
¯l
tr
)
e
w
.
e
D
h
,
i
t
u
c
h
r
h
e
in
i
n
g
s
u
t
m
i
h
n
e
b
d
e
e
p
r
p
ro
e
o
n
c
f
e
d
b
s
e
a
s
n
c
t
o
k
f
o
tr
s
f
a
e
c
t
a
h
k
r
e
i
c
n
h
t
g
i
r
n
e
i
g
e
s
(19) size [41]. Therefore, the expected time complexity to obtain
where a = log S x, b = log S y and c = log S z with k-nearest neighbors on the ikd-Tree is O(logn).
n L n L n L
x y z
a,b,c (cid:62) 0. ∆ , ∆ and ∆ are the minimal, median
min med max VI. BENCHMARKRESULTS
andmaximalvalueamonga,bandc.α(u)istheflajolet-puech
function with u ∈ [0,1], where particular value is provided: In this section, extensive experiments in terms of accuracy,
1 2 robustness, and computational efficiency are conducted on
α( )=0.7162 and α( )=0.3949.
3 3 variousopendatasets.Wefirstevaluateourdatastructure,i.e.,
Proof. The asymptotic time complexity for range search of ikd-Tree, against other data structures for kNN search on 18
an axis-aligned hypercube on a k-d tree is provided in [56]. datasetsequencesofdifferentsizes.TheninSection.VI-C,we
The box-wise delete can be viewed as a range search except compare the accuracy and processing time of FAST-LIO2 on
that lazy labels are attached to the tree nodes, which is O(1). 19 sequences. All the sequences are chosen from 5 different
Therefore, the conclusion of range search can be applied to datasetscollectedbybothsolid-stateLiDAR[15]andspinning
the box-wise delete and search on the ikd-Tree which leads to LiDARs.ThefirstdatasetisfromtheworkLILI-OM[17]and
O(H(n)). (cid:4) iscollectedbyasolid-state3DLiDARLivoxHorizon4,which
hasnon-repetitivescanpatternand81.7◦ (Horizontal)×25.1◦
The time complexity of insertion with on-tree downsam-
(Vertical) FoV, at a typical scan rate of 10 Hz, referred to
pling is given as
as lili. The gyroscope and accelerometer measurements are
Lemma2. Thetimecomplexityofpointinsertionwithon-tree sampled at 200 Hz by a 6-axis Xsens MTi-670 IMU. The
downsampling in Algorithm 2 on ikd-Tree is O(logn). data is recorded in the university campus and urban streets
with structured scenes. The second dataset is from the work
Proof. The downsampling method on the ikd-Tree is com-
LIO-SAM[30]inMITcampusandcontainsseveralsequences
posed of box-wise search and delete followed by the point collected by a VLP-16 LiDAR5 sampled at 10 Hz and a
insertion. By applying Lemma 1, the time complexity of
MicroStrain 3DM-GX5-25 9-axis IMU sampled at 1000 Hz,
downsample is O(H(n)). Generally, the downsample cube
referred to as liosam. It contains different kinds of scenes,
C is very small comparing with the entire space. Therefore,
D includingstructuredbuildingsandforestsoncampus.Thethird
thenormalizedrange∆x,∆y,and∆zaresmall,andthevalue
of ∆ min satisfies the condition (*) for the time complexity of 4https://www.livoxtech.com/horizon
O(logn). 5https://velodynelidar.com/products/puck-lite/

11
TABLEII B. Data structure Evaluation
THEDATASETSFORBENCHMARK
1) Evaluation Setup: We select three state-of-art imple-
LiDAR IMU mentations of dynamic data structure to compare with our
Type Line Type Rate ikd-Tree: The boost geometry library implementation of R∗-
lili Solid-state — 6-axis 200Hz tree [60], the Point Cloud Library implementation of octree
utbm Spinning 32 6-axis 100Hz
[61] and the nanoflann [54] implementation of dynamic k-
ulhk Spinning 32 9-axis 100Hz
nclt Spinning 32 9-axis 100Hz d tree. These tree data structure implementations are chosen
liosam Spinning 16 9-axis 1000Hz because of their high implementation efficiency. Moreover,
1InordertomakeLIO-SAMworks,theIMUrateindatasetncltisincreased they support dynamic operations (i.e., point insertion, delete)
from50to100Hz throughzero-orderinterpolation. and range (or radius) search that is necessary to be integrated
with FAST-LIO2 for a fair comparison with ikd-Tree. For the
map downsampling, since the other data structures do not
dataset“utbm”[57]iscollectedwithahuman-drivingrobocar
support on-tree downsampling as ikd-Tree, we apply a similar
in maximum 50 km/h speed which has two 10 Hz Velodyne
HDL-32E LiDAR6 and 100 Hz Xsens MTi-28A53G25 IMU. approach as detailed in V-C by utilizing their ability of range
search(foroctreeandR∗-tree)orradiussearch(fornanoflann
In this paper, we only consider the left LiDAR. The fourth
k-dtree).Morespecifically,foroctreeandR∗-tree,theirrange
dataset “ulhk” [58] contains the 10 Hz LiDAR data from
searchdirectlyreturnspointswithinthetargetcuboidC (see
Velodyne HDL-32E and 100 Hz IMU data from a 9-axis D
Algorithm 2). For nanoflann k-d tree, the target cuboid C
Xsens MTi-10 IMU. All the sequences of utbm and ulhk D
is firstly split into small cubes whose edge length equals the
are collected in structured urban areas by a human-driving
minimal edge length of the cuboid. Then the points inside
vehicle while ulhk also contains many moving vehicles. The
the circumcircle of each small cube are obtained by radius
lastone,“nclt”[59]isalarge-scale,long-termautonomyUGV
search, after which points outside the cuboid are filtered out
(unmannedgroundvehicle)datasetcollectedintheUniversity
viaalinearapproachwhilepointsinsidethetargetcuboidC
of Michigan’s North Campus. The nclt dataset contains 10 D
remain. Finally, similar to Algorithm 2, points in C other
Hz data from a Velodyne HDL-32E LiDAR and 50 Hz data D
thanthenearestpointtothecenterareremovedfromthemap.
from Microstrain MS25 IMU. The nclt dataset has a much
For the box-wise delete operation required by map move (see
longer duration and amount of data than other datasets and
Section. V-A), it is achieved by removing points within the
contains several open scenes such as a large open parking lot.
specified cuboid one by one according to the point indices
The datasets information including the sensors’ type and data
obtained from the respective range or radius search.
rate is summarized in Table.II. The details about all the 37
sequences used in this section, including name, duration, and All the four data structure implementations are integrated
distance, are listed in Table. VIII of Appendix. A. with FAST-LIO2 and their time performance are evaluated on
18 sequences of different sizes. We run the FAST-LIO2 with
each data structure for each sequence and record the time for
A. Implementation
kNN search, point insertion (with map downsampling), box-
We implemented the proposed FAST-LIO2 system in C++ wise delete due to map move, the number of new scan points,
and Robots Operating System (ROS). The iterated Kalman andthenumberofmappoints(i.e.,treesize)ateachstep.The
filter is implemented based on the IKFOM toolbox presented number of nearest neighbors to find is 5.
in our previous work [55]. In the default configuration, the
2) Comparison Results: We first compare the time con-
local map size L is chosen as 1000 m, and the LiDAR raw
sumption of point insertion (with map downsampling) and
points are directly fed into state estimation after a 1:4 (one
kNN search at different tree sizes across all the 18 sequences.
out of four LiDAR points) temporal downsampling. Besides,
For each evaluated tree size S, we collect the processing time
the spatial downsample resolution (see Algorithm 2) is set
attreesizeof[S−5%S,S+5%S]toobtainasufficientnumber
to l = 0.5m for all the experiments. The parameter of ikd-
of samples. Fig. 5 shows the average time consumption of
Tree is set to α = 0.6, α = 0.5 and N = 1500.
bal del max insertion and kNN search per single target point. The octree
The computation platform for benchmark comparison is a
achieves the best performance in point insertion, albeit the
lightweight UAV onboard computer: DJI Manifold 2-C7 with
gap with the other is small (below 1 µs), but its inquiry
a 1.8 GHz quad-core Intel i7-8550U CPU and 8 GB RAM.
time is much higher due to the unbalanced tree structure. For
For FAST-LIO2, we also test it on an ARM processor that
nanoflann k-d tree, the insertion time is often slightly shorter
is typically used in embedded systems with reduced power than the ikd-Tree and R∗-tree, but huge peaks occasionally
and cost. The ARM platform is Khadas VIM38 which has a
occur due to its logarithmic structure of organizing a series of
low-power 2.2 GHz quad-core Cortex-A73 CPU and 4 GB
k-d trees. Such peaks severely degrade the real-time ability,
RAM, denoted as the keyword “ARM”. We denote “FAST-
especiallywhenmaintainingalargemap.Fork-nearestneigh-
LIO2 (ARM)” as the implementation of FAST-LIO2 on the
bor search, nanoflann k-d tree consumes slightly higher time
ARM-based platform.
thanourikd-Tree,especiallywhenthetreesizebecomeslarge
(105 ∼ 106). The R∗-tree achieves a similar insertion time
6https://velodynelidar.com/products/hdl-32e/
7https://www.dji.com/cn/manifold-2/specs with ikd-Tree but with a significantly higher search time for
8https://www.khadas.com/vim3 large tree sizes. Finally, we can see that the time of insertion

12
TABLEIII
THECOMPARISONOFAVERAGETIMECONSUMPTIONPERSCANONINCREMENTALUPDATES,kNNSEARCHANDTOTALTIME
|     |     | IncrementalUpdate1[ms] |     |         |     |     | kNNSearch2[ms] |     |         |     |     | Total[ms] |         |     |
| --- | --- | ---------------------- | --- | ------- | --- | --- | -------------- | --- | ------- | --- | --- | --------- | ------- | --- |
|     |     |                        |     | R∗-tree |     |     |                |     | R∗-tree |     |     |           | R∗-tree |     |
ikd-Tree nanoflann Octree ikd-Tree nanoflann Octree ikd-Tree nanoflann Octree
utbm 1 3.23 3.43 2.12 3.94 15.19 15.80 42.88 22.56 18.42 19.22 45.00 26.50
utbm 2 3.40 3.65 2.24 4.18 15.52 16.09 44.70 23.46 18.93 19.75 46.94 27.64
utbm 3 3.77 4.17 2.36 4.52 16.83 18.54 45.72 23.12 20.60 22.70 48.08 27.64
utbm 4 3.52 3.70 2.26 4.32 16.53 17.60 44.80 24.74 20.06 21.30 47.06 29.06
utbm 5 3.34 3.60 2.21 4.21 15.51 16.65 45.42 23.38 18.85 20.25 47.63 27.58
utbm 6 3.61 4.12 2.34 4.60 16.25 17.14 43.06 23.49 19.86 21.27 45.40 28.09
utbm 7 3.82 4.62 2.55 5.26 15.42 16.97 42.06 25.87 19.24 21.59 44.61 31.13
ulhk 1 1.97 1.87 1.12 2.30 18.23 21.73 48.30 23.45 20.20 23.60 49.43 25.75
ulhk 2 3.51 3.43 2.32 4.23 22.26 26.07 64.56 31.75 25.77 29.49 66.88 35.98
ulhk 3 1.60 1.58 1.10 1.93 13.62 14.87 42.65 20.49 15.22 16.45 43.74 22.42
nclt 1
1.14 1.59 0.99 2.07 14.50 18.83 41.58 28.07 15.64 20.41 42.57 30.14
nclt 2 1.35 2.04 1.36 2.66 14.68 18.99 46.56 29.20 16.03 21.03 47.91 31.86
nclt 3 1.00 1.42 1.03 2.20 14.41 19.25 46.19 30.10 15.42 20.67 47.22 32.29
lili 1 1.41 1.42 0.83 1.79 9.20 9.71 26.31 12.65 10.61 11.13 27.15 14.44
lili 2 1.53 1.50 0.84 1.81 8.94 9.27 26.18 13.43 10.47 10.77 27.02 15.24
lili 3 1.10 1.14 0.63 1.38 8.46 8.87 25.45 13.18 9.57 10.00 26.08 14.56
lili 4 0.96 0.99 0.62 1.39 10.69 11.97 32.55 15.71 11.65 12.96 33.17 17.10
lili 5 1.22 1.28 0.80 1.63 10.23 11.34 33.53 12.78 11.45 12.62 34.33 14.41
1Averagetimeconsumptionperscanofincrementalupdates,includingpoint-wiseinsertionwithon-treedownsamplingandbox-wisedelete.
2Averagetimeconsumptionperscanofsingle-threadkNNsearch.
Search Time Per Point Tree achieves the best overall performance among all other
|     |     |     |     |     |     |     | data structures. |     |     |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | ---------------- | --- | --- | --- | --- | --- | --- | --- |
)s
u15
( e nanoflann Weshouldremarkthatwhilethenanoflannk-dtreeachieves
m
iT O c tr e e seemly similar performance with ikd-Tree, the peak insertion
|  g 10 | R*  |     |     |     |     |     |     |     |     |     |     |     |     |     |
| ----- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
- tr e e time has more profound causes, and its impact on LiDAR
| n is | ikd-Tree |     |     |     |     |     |     |     |     |     |     |     |     |     |
| ---- | -------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
s
| e   |     |     |     |     |     |     | odometry | and | mapping | is  | severe. | The nanoflann |     | k-d tree |
| --- | --- | --- | --- | --- | --- | --- | -------- | --- | ------- | --- | ------- | ------------- | --- | -------- |
c o 5
rP deletes a point by only masking it without actually deleting it
| 104 |     | 105 |     | 106 |     | 107 |     |     |     |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
fromthetree.Consequently,evenwithmapdownsamplingand
Tree size
|     |     |     |     |     |     |     | map move, | the | deleted | points | remain | on the tree | affecting | the |
| --- | --- | --- | --- | --- | --- | --- | --------- | --- | ------- | ------ | ------ | ----------- | --------- | --- |
Insertion Time Per Point subsequent inquiry and insertion performance. The resultant
30
)s nanoflann tree size grows much quicker than ikd-Tree and others, a
| u   | Octree |     |     |     |     |     |     |     |     |     |     |     |     |     |
| --- | ------ | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
( e phenomenon also observed from Fig. 5. The effect could be
| m   | R*-tree |     |     |     |     |     |     |     |     |     |     |     |     |     |
| --- | ------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
iT10
ikd-Tree small for short sequences (ulhk and lili) but becomes evident
 g
| n is |     |     |     |     |     |     | forlongsequences(utbmandnclt).Thetreesizeofnanoflann |     |     |     |     |     |     |     |
| ---- | --- | --- | --- | --- | --- | --- | ---------------------------------------------------- | --- | --- | --- | --- | --- | --- | --- |
s
| e   |     |     |     |     |     |     | k-d tree | exceeds | 6 × | 106 | in utbm | datasets and | 107 | in nclt |
| --- | --- | --- | --- | --- | --- | --- | -------- | ------- | --- | --- | ------- | ------------ | --- | ------- |
c o
rP 3
|     |     |     |           |     |     |     | datasets, | whereas      | the     | maximal       | tree      | size of ikd-Tree |            | reaches |
| --- | --- | --- | --------- | --- | --- | --- | --------- | ------------ | ------- | ------------- | --------- | ---------------- | ---------- | ------- |
| 104 |     | 105 |           | 106 |     | 107 |           |              |         |               |           |                  |            |         |
|     |     |     |           |     |     |     | 2×106     | and 3.6×106, |         | respectively. |           | The maximal      | processing |         |
|     |     |     | Tree size |     |     |     |           |              |         |               | nanoflann |                  |            | s       |
|     |     |     |           |     |     |     | time of   | incremental  | updates |               | on        | all              | exceeds    | 3 in    |
Fig.5. Datastructurecomparisonoverdifferenttreesize. sevenutbmdatasetsand7sinthreencltdatasetswhileourikd-
|              |              |     |         |        |             |     | Treekeepsthemaximalprocessingtimeat214.4msinnclt |            |      |       |           |               |         | 2      |
| ------------ | ------------ | --- | ------- | ------ | ----------- | --- | ------------------------------------------------ | ---------- | ---- | ----- | --------- | ------------- | ------- | ------ |
|              |              |     |         |        |             |     | and smaller                                      | than       | 150  | ms in | the rest  | 17 sequences. | While   | this   |
|              |              |     |         |        |             |     | peaked                                           | processing | time | of    | nanoflann | does not      | heavily | affect |
| with on-tree | downsampling |     | and kNN | search | of ikd-Tree |     | is                                               |            |      |       |           |               |         |        |
theoverallreal-timeabilityduetoitslowoccurrence,itcauses
indeedproportionaltologn,whichisconsistentwiththetime
|              |          |                |          |             |                |     | a catastrophic |            | delay for | subsequent |     | control. |     |     |
| ------------ | -------- | -------------- | -------- | ----------- | -------------- | --- | -------------- | ---------- | --------- | ---------- | --- | -------- | --- | --- |
| complexity   | analysis | in Section.    | V-F.     |             |                |     |                |            |           |            |     |          |     |     |
| For any      | map      | data structure | to be    | used in     | LiDAR odometry |     |                |            |           |            |     |          |     |     |
|              |          |                |          |             |                |     | C. Accuracy    | Evaluation |           |            |     |          |     |     |
| and mapping, |          | the total      | time for | map inquiry | (i.e.,         | kNN |                |            |           |            |     |          |     |     |
search) and incremental map update (i.e., point insertion with In this section, we compare the overall system FAST-LIO2
downsampling and box-delete due to map move) ultimately against other state-of-the-art LiDAR-inertial odometry and
affects the real-time ability. This total time is summarized in mapping systems, including LILI-OM [17], LIO-SAM [30],
TableIII.Itisseenthatoctreeperformsthebestinincremental andLINS[31].SinceFAST-LIO2isanodometrywithoutany
updates in most datasets, followed closely by the ikd-Tree loop detection or correction, for the sake of fair comparison,
and the nanoflann k-d tree. In kNN search, the ikd-Tree has the loop closure module of LILI-OM and LIO-SAM was
the best performance while the ikd-Tree and nanoflann k-d deactivated, while all other functions such as sliding window
tree outperforms the other two by large margins, which is optimization are enabled. We also perform ablation study on
consistent with the past comparative study [42, 43]. The ikd- FAST-LIO2: to understand the influence of the map size,

13
TABLEIV
ABSOLUTETRANSLATIONALERRORS(RMSE,METERS)INSEQUENCESWITHGOODQUALITYGROUNDTRUTH
utbm 8 utbm 9 utbm 10 ulhk 4 nclt 4 nclt 5 nclt 6 nclt 7 nclt 8 nclt 9 nclt 10 liosam 1
FAST-LIO2(2000m) 25.3 51.6 16.89 2.57 8.63 6.66 21.01 6.59 30.59 5.72 17.14 4.62
FAST-LIO2(1000m) 27.29 51.6 16.8 2.57 8.71 6.68 20.96 6.58 30.08 5.56 16.29 4.58
FAST-LIO2(800m) 25.8 51.86 17.23 2.57 8.72 6.65 21.03 6.99 30.74 5.95 16.73 4.58
FAST-LIO2(600m) 27.75 52.09 17.3 2.57 8.58 6.69 20.96 6.82 30.24 5.8 16.81 4.58
FAST-LIO2(Feature) 27.21 53.81 22.59 2.61 8.5 7.82 20.57 6.77 31.17 6.09 16.61 7.85
LILI-OM 59.48 782.11 17.59 2.29 317.77 12.42 260.76 12.17 276.74 7.39 328.87 18.78
|         |     |     | —1  |     |     |      |      |      | ×2  |       |       |     |      |        |      |
| ------- | --- | --- | --- | --- | --- | ---- | ---- | ---- | --- | ----- | ----- | --- | ---- | ------ | ---- |
| LIO-SAM |     |     |     | —   | —   | 3.52 | 9461 | 7.15 |     | 22.26 | 44.83 |     | 7.43 | 1077.5 | 4.75 |
LINS 48.17 54.35 60.48 3.11 65.95 1051 243.87 378.99 106.03 11.13 2995.9 880.92
1DatasetutbmdoesnotproducetheattitudequaterniondatawhichisnecessaryforLIO-SAM,thereforeLIO-SAMdoesnotworkonallthesequences
inutbmdataset,denotedas—.
2×denotesthatthesystemtotallyfailed.
we run the algorithm in various map sizes L of 2000 m, on other sequences where LILI-OM, LIO-SAM, and LINS
800 m, 600 m, besides the default 1000 m; to evaluate the can work normally, their performance is still outperformed by
effectiveness of direct method against feature-based methods, FAST-LIO2 with large margins. Finally, it should be noted
we add a feature extraction module from FAST-LIO [22] that the sequence liosam 1 is directly drawn from the work
(optimizedforsolid-stateLiDAR)andBALM[20](optimized LIO-SAM [30] so the algorithm has been well-tuned for the
for spinning LiDAR). The results are reported under the data. However, FAST-LIO2 still achieves higher accuracy.
keyword “Feature”. All the experiments are conducted in the 2) Drift Benchmark: The end-to-end errors are reported in
Manifold 2-C platform (Intel). Table.V.TheoveralltrendissimilartotheRMSEbenchmark
We perform evaluations on all the five datasets: lili, lisam, results. FAST-LIO2 or its variants achieves the lowest drift in
|     |     |     |     |     |     |     |     | 5 of the | total 7 | sequences. | We  | show | an example, |     | ulhk 6 se- |
| --- | --- | --- | --- | --- | --- | --- | --- | -------- | ------- | ---------- | --- | ---- | ----------- | --- | ---------- |
utbm,ulhk,andnclt.Sincenotallsequenceshavegroundtruth
(affectedbytheweather,GPSquality,etc.),weselectatotalof quence,inthevideoavailableathttps://youtu.be/2OvjGnxszf8.
|     |     |     |     |     |     |     |     | It should | be noted | that | the LILI-OM |     | has tuned | parameters | for |
| --- | --- | --- | --- | --- | --- | --- | --- | --------- | -------- | ---- | ----------- | --- | --------- | ---------- | --- |
19sequencesfromthefivedatasets.These19sequenceseither
have a good ground truth trajectory (as recommended by the each of their own sequences lili while parameters of FAST-
dataset author) or end at the starting position. Therefore, two LIO2 are kept the same among all the sequences. LIO-SAM
|           |          |               |     |              |     |            |     | shows good | performance |     | in  | its own | sequences | liosam | 2 and |
| --------- | -------- | ------------- | --- | ------------ | --- | ---------- | --- | ---------- | ----------- | --- | --- | ------- | --------- | ------ | ----- |
| criteria, | absolute | translational |     | error (RMSE) | and | end-to-end |     |            |             |     |     |         |           |        |       |
error, are computed and evaluated. liosam 3 but cannot keep it on other sequences such as ulhk.
|         |            |     |     |      |              |     |     | The LINS | performs | worse | than | LIO-SAM | in  | liosam | and ulhk |
| ------- | ---------- | --- | --- | ---- | ------------ | --- | --- | -------- | -------- | ----- | ---- | ------- | --- | ------ | -------- |
| 1) RMSE | Benchmark: |     | The | RMSE | are computed | and | re- |          |          |       |      |         |     |        |          |
ported in Table. IV. It is seen that increasing the map size of datasets and failed in liosam 2 (garden sequence from [30])
|            |           |            |         |          |           |          |        | because      | the two | sequences |            | are recorded | with          | large | rotation |
| ---------- | --------- | ---------- | ------- | -------- | --------- | -------- | ------ | ------------ | ------- | --------- | ---------- | ------------ | ------------- | ----- | -------- |
| FAST-LIO2  | increases | the        | overall | accuracy | as the    | new      | can is |              |         |           |            |              |               |       |          |
|            |           |            |         |          |           |          |        | speeds while | the     | feature   | points     | used         | by LINS       | are   | too few. |
| registered | to older  | historical | points  | when     | the LiDAR | revisits |        |              |         |           |            |              |               |       |          |
|            |           |            |         |          |           |          |        | Also, in     | most    | of the    | sequences, | the          | feature-based |       | FAST-LIO |
| a previous | place.    | When       | the map | size     | is over   | 2000 m,  | the    |              |         |           |            |              |               |       |          |
performssimilarlytothedirectmethodexceptforthesequence
accuracyincrementisnotpersistentastheodometrydriftmay
cause possible false point match with too old map points, a lili 7, which contains many trees and large open areas that
featureextractionwillremovemanyeffectivepointsfromtrees
| typical                          | phenomenon  | of  | any odometry. |     | Moreover,  | the        | direct |             |            |     |     |     |     |     |     |
| -------------------------------- | ----------- | --- | ------------- | --- | ---------- | ---------- | ------ | ----------- | ---------- | --- | --- | --- | --- | --- | --- |
|                                  |             |     |               |     |            |            |        | and faraway | buildings. |     |     |     |     |     |     |
| method                           | outperforms | the | feature-based |     | variant of | FAST-LIO2  |        |             |            |     |     |     |     |     |     |
| inmostsequencesexceptfortwo,nclt |             |     |               |     | 4andnclt   | 6,wherethe |        |             |            |     |     |     |     |     |     |
difference is tiny and negligible. This proves the effectiveness D. Processing Time Evaluation
| of the direct | method. |     |     |     |     |     |     |          |       |     |            |      |     |           |      |
| ------------- | ------- | --- | --- | --- | --- | --- | --- | -------- | ----- | --- | ---------- | ---- | --- | --------- | ---- |
|               |         |     |     |     |     |     |     | Table.VI | shows | the | processing | time | of  | FAST-LIO2 | with |
Compared with other LIO methods, FAST-LIO2 or its differentconfigurations,LILI-OM,LIO-SAM,andLINSinall
variant achieves the best performances in 18 of all 19 data the sequences. The FAST-LIO2 is an integrated odometry and
sequences and is the most robust LIO method among all the mapping architecture, where at each step the map is updated
experiments. The only exception is on ulhk 4 where LILI- following immediately the odometry update. Therefore, the
OM shows slightly higher accuracy than FAST-LIO. Notably, total time (“Total” in Table.VI) includes all possible proce-
LILI-OM shows very large drift in utbm 9, nclt 4, nclt 6, duresoccurredintheodometry,includingfeatureextractionif
nclt 8andnclt 10.Thereasonisthatitssliding-windowback- any(e.g.,forthefeature-basedvariant),motioncompensation,
end fusion (mapping) fails as the map point number grows kNN search, and state estimation, and mapping. It should
large. Hence its pose estimation relies solely on the front-end be noted that the mapping includes point insertion, box-wise
odometry which quickly accumulates the drift. LINS works delete, and tree re-balancing. On the other hand, LILI-OM,
similarly badly in nclt 5, nclt 6, nclt 7, nclt 10. LIO-SAM LIO-SAM, and LINS all have separate odometry (including
also shows large drift at nclt 4, nclt 10 due to the failure of feature extraction, and rough pose estimation) and mapping
back-end factor graph optimization with the very long time (such as back-end fusion in LILI-OM [17], incremental
and long-distance data. The video of an example, nclt 10 se- smoothing and mapping in LIO-SAM [30] and Map-refining
quence, is available at https://youtu.be/2OvjGnxszf8. Besides, inLINS[31]),whoseaverageprocessingtimeperLiDARscan

14
TABLEV
ENDTOENDERRORS(METERS)
|     |     |      |      |      |      |      | 2 3           |     |     |     |     |     |     |     |     |
| --- | --- | ---- | ---- | ---- | ---- | ---- | ------------- | --- | --- | --- | --- | --- | --- | --- | --- |
|     |     |      |      |      | 5    | 6    | masoil masoil |     |     |     |     |     |     |     |     |
|     |     | 6    | 7    | 8    |      |      |               |     |     |     |     |     |     |     |     |
|     |     |      |      |      | khlu | khlu |               |     |     |     |     |     |     |     |     |
|     |     | ilil | ilil | ilil |      |      |               |     |     |     |     |     |     |     |     |
FAST-LIO2
0.14 1.92 21.35 0.33 0.12 <0.1 9.23 Fig. 6. Three different platforms: (a) 280 mm wheelbase small scale
(2000m) quadrotorUAVcarryingaforward-lookingLivoxAviaLiDAR,(b)handheld
FAST-LIO2 platforms, (c) 750 mm wheelbase quadrotor UAV carrying a down-facing
|     | <0.1 | 1.63 | 17.39 | 0.39 | <0.1 | <0.1 | 9.50 |     |     |     |     |     |     |     |     |
| --- | ---- | ---- | ----- | ---- | ---- | ---- | ---- | --- | --- | --- | --- | --- | --- | --- | --- |
(1000m) Livox Avia LiDAR. All three platforms carry the same DJI Manifold-
FAST-LIO2
<0.1 1.88 21.59 0.40 <0.1 <0.1 9.49 2C onboard computer. The video of real-world experiments is available at
(800m)
https://youtu.be/2OvjGnxszf8.
FAST-LIO2
|     | 0.22 | 1.37 | 23.74 | 0.39 | <0.1 | <0.1 | 9.23 |     |     |     |     |     |     |     |     |
| --- | ---- | ---- | ----- | ---- | ---- | ---- | ---- | --- | --- | --- | --- | --- | --- | --- | --- |
(600m)
| FAST-LIO2 |     |     |     | 0.32 | <0.1 | <0.1 |     |     |     |     |     |     |     |     |     |
| --------- | --- | --- | --- | ---- | ---- | ---- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
(Feature) 0.20 3.89 21.99 12.11 the application of mobile mapping, and a GPS-navigated
LILI-OM 0.80 4.13 15.60 1.84 7.89 1.95 13.79 750 mm wheelbase quadrotor UAV for the application of
| LIO-SAM |     | —1  | —   | — 0.83 | 2.88 | <0.1 | 8.61     |                 |            |         |       |           |           |         |         |
| ------- | --- | --- | --- | ------ | ---- | ---- | -------- | --------------- | ---------- | ------- | ----- | --------- | --------- | ------- | ------- |
|         |     |     |     |        |      |      |          | aerial mapping. |            | The 280 | mm    | wheelbase | quadrotor |         | is used |
| LINS    |     | —   | —   | — 0.90 | 6.92 |      | ×2 29.90 |                 |            |         |       |           |           |         |         |
|         |     |     |     |        |      |      |          | for indoor      | aggressive | flight  | test, | see       | section   | VII-B2, | so that |
1SincetheLIO-SAMandLINSarebothdevelopedonlyforspinning the LiDAR is installed face-forward. The 750 mm wheelbase
LiDAR,theydonotworkonthelilidatasetwhichisrecordedbya
|     |     |     |     |     |     |     |     | quadrotor | UAV, | developed | by  | Ambit-Geospatial |     | company9, | is  |
| --- | --- | --- | --- | --- | --- | --- | --- | --------- | ---- | --------- | --- | ---------------- | --- | --------- | --- |
solid-stateLiDARLivoxHorizon.
2×denotesthatthesystemtotallyfailed. used for the aerial scanning, see section VII-C, so that the
|     |     |     |     |     |     |     |     | LiDAR             | is facing | down     | to the | ground. | In    | all platforms, | we       |
| --- | --- | --- | --- | --- | --- | --- | --- | ----------------- | --------- | -------- | ------ | ------- | ----- | -------------- | -------- |
|     |     |     |     |     |     |     |     | use a solid-state |           | 3D LiDAR | Livox  | Avia10  | which | has a          | built-in |
arereferredtoas“Odo.”and“Map.”respectivelyinTable.VI. IMU(modelBMI088),a70.4◦ (Horizontal)×77.2◦ (Vertical)
ThetwoprocessingtimeissummeduptocomparewithFAST-
circularFoV,andanunconventionalnon-repetitivescanpattern
LIO2.
|              |            |      |         |          |              |     |          | that is different |           | from the        | Livox | Horizon   | or Velodyne |          | LiDARs |
| ------------ | ---------- | ---- | ------- | -------- | ------------ | --- | -------- | ----------------- | --------- | --------------- | ----- | --------- | ----------- | -------- | ------ |
| From         | Table. VI, | we   | can see | that the | FAST-LIO2    |     | consumes |                   |           |                 |       |           |             |          |        |
|              |            |      |         |          |              |     |          | used previously   |           | in Section.     | VI.   | Since     | FAST-LIO2   | does     | not    |
| considerably | less       | time | than    | other    | LIO methods, |     | being x8 |                   |           |                 |       |           |             |          |        |
|              |            |      |         |          |              |     |          | extract           | features, | it is naturally |       | adaptable | to          | this new | LiDAR. |
fasterthanLILI-OM,x10fasterthanLIO-SAM,andx6faster In all the following experiments, FAST-LIO2 uses the default
| than LINS.   | Even       | if        | only considering |           | the         | processing | time         |                 |                   |               |          |              |        |            |        |
| ------------ | ---------- | --------- | ---------------- | --------- | ----------- | ---------- | ------------ | --------------- | ----------------- | ------------- | -------- | ------------ | ------ | ---------- | ------ |
|              |            |           |                  |           |             |            |              | configurations  |                   | (i.e., direct | method   | with         | map    | size 1000  | m).    |
| for odometry | of         | other     | methods,         | FAST-LIO2 |             | is         | still faster |                 |                   |               |          |              |        |            |        |
|              |            |           |                  |           |             |            |              | Unless          | stated otherwise, |               | the scan | rate         | is set | at 100 Hz, | and    |
| in most      | sequences  | except    | for              | four.     | The overall |            | processing   |                 |                   |               |          |              |        |            |        |
|              |            |           |                  |           |             |            |              | the computation |                   | platform      | is the   | DJI manifold |        | 2-C used   | in the |
| time of      | fast-LIO2, | including |                  | both      | odometry    | and        | mapping,     |                 |                   |               |          |              |        |            |        |
previous section.
| is almost | the same | as  | the odometry |     | part | of LIO-SAM, | x3  |     |     |     |     |     |     |     |     |
| --------- | -------- | --- | ------------ | --- | ---- | ----------- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
fasterthanLILI-OMandoverx2fasterthanLINS.Comparing
the different variants of FAST-LIO2, the processing time B. Private Dataset
for different map sizes are very similar, meaning that the 1) Detail Evaluation of Processing Time: In order to val-
| mapping | and kNN | search | with | our | ikd-Tree | is insensitive |     | to        |           |             |     |     |            |     |         |
| ------- | ------- | ------ | ---- | --- | -------- | -------------- | --- | --------- | --------- | ----------- | --- | --- | ---------- | --- | ------- |
|         |         |        |      |     |          |                |     | idate the | real-time | performance |     | of  | FAST-LIO2, | we  | use the |
map size. Furthermore, the feature-based variant and direct handheldplatformtocollectasequenceat100Hz scanratein
method FAST-LIO2 have roughly similar processing times. a large-scale outdoor-indoor hybrid scene. The sensor returns
| Although | feature | extraction | takes | additional |     | processing | time |                 |          |     |                 |     |        |          |        |
| -------- | ------- | ---------- | ----- | ---------- | --- | ---------- | ---- | --------------- | -------- | --- | --------------- | --- | ------ | -------- | ------ |
|          |         |            |       |            |     |            |      | to the starting | position |     | after traveling |     | around | 650m. It | should |
to extract the feature points, it leads to much fewer points be noted that the LILI-OM also supports solid-state LiDAR,
| (hence | less time) | for | the subsequent |     | kNN | search | and state |              |     |           |       |             |            |     |        |
| ------ | ---------- | --- | -------------- | --- | --- | ------ | --------- | ------------ | --- | --------- | ----- | ----------- | ---------- | --- | ------ |
|        |            |     |                |     |     |        |           | but it fails | in  | this data | since | its feature | extraction |     | module |
estimation. On the other hand, the direct method saves the produces too few features at the 100 Hz scan rate. The map
feature extraction time for points registration. Allowed by built by FAST-LIO2 in real-time is shown in Fig. 7, which
thesuperiorcomputationefficiencyofFAST-LIO2,wefurther
|              |        |          |           |          |            |         |           | shows small | drift       | (i.e.,   | 0.14        | m) and | good    | agreement       | with |
| ------------ | ------ | -------- | --------- | -------- | ---------- | ------- | --------- | ----------- | ----------- | -------- | ----------- | ------ | ------- | --------------- | ---- |
| implemented  | it     | with the | default   | map      | size (1000 | m,      | see VI-C) | satellite   | maps.       |          |             |        |         |                 |      |
| on the       | Khadas | VIM3     | (ARM)     | embedded | computer.  |         | The run   |             |             |          |             |        |         |                 |      |
|              |        |          |           |          |            |         |           | For the     | computation |          | efficiency, | we     | compare | FAST-LIO2       |      |
| time results | show   | that     | FAST-LIO2 |          | can also   | achieve | 10 Hz     |             |             |          |             |        |         |                 |      |
|              |        |          |           |          |            |         |           | with its    | predecessor | FAST-LIO |             | [22]   | on the  | Intel (Manifold |      |
real-time performance that has not been demonstrated on an 2-C) computer. For FAST-LIO2, we additionally test on the
| ARM-based | platform |     | by any prior | work. |     |     |     |             |     |         |         |           |     |                    |     |
| --------- | -------- | --- | ------------ | ----- | --- | --- | --- | ----------- | --- | ------- | ------- | --------- | --- | ------------------ | --- |
|           |          |     |              |       |     |     |     | ARM (Khadas |     | VIM3)   | onboard | computer. | The | difference         | be- |
|           |          |     |              |       |     |     |     | tween these | two | methods | is that | FAST-LIO  |     | is a feature-based |     |
VII. REAL-WORLDEXPERIMENTS method, and it retrieves map points in the current FoV to
|     |     |     |     |     |     |     |     | build a | new static | k-d | tree for | kNN | search | at every | step. |
| --- | --- | --- | --- | --- | --- | --- | --- | ------- | ---------- | --- | -------- | --- | ------ | -------- | ----- |
A. Platforms
|         |               |        |            |     |           |     |              | The detailed | time   | consumption |     | of individual |          | components    | for |
| ------- | ------------- | ------ | ---------- | --- | --------- | --- | ------------ | ------------ | ------ | ----------- | --- | ------------- | -------- | ------------- | --- |
| Besides | the benchmark |        | evaluation |     | where     | the | datasets are |              |        |             |     |               |          |               |     |
|         |               |        |            |     |           |     |              | processing   | a scan | is shown    | in  | Table.        | VII. The | preprocessing |     |
| mainly  | collected     | on the | ground,    | we  | also test | our | FAST-LIO2    |              |        |             |     |               |          |               |     |
referstodatareceptionandformatting,whichareidenticalfor
| in a variety | of            | challenging | data  | collected | by        | other     | platforms |     |     |     |     |     |     |     |     |
| ------------ | ------------- | ----------- | ----- | --------- | --------- | --------- | --------- | --- | --- | --- | --- | --- | --- | --- | --- |
| (see Fig.    | 6), including |             | a 280 | mm        | wheelbase | quadrotor | for       |     |     |     |     |     |     |     |     |
9http://www.ambit-geospatial.com.hk
the application of UAV navigation, a handheld platform for 10https://www.livoxtech.com/de/avia

15
TABLEVI
THEAVERAGEPROCESSINGTIMEPERSCANBENCHMARKINMILLISECONDS
FAST-LIO2 FAST-LIO2 FAST-LIO2 FAST-LIO2 FAST-LIO2 FAST-LIO2 LILI-OM LIO-SAM LINS
|     |     | (2000) | (1000) | (800) | (600) | (Feature) | (ARM) |     |     |     |     |     |
| --- | --- | ------ | ------ | ----- | ----- | --------- | ----- | --- | --- | --- | --- | --- |
Total Total Total Total Total Total Odo. Map. Odo. Map. Odo. Map.
lili 6 13.15 12.56 13.22 15.92 15.35 45.58 68.95 58.46 — — — —
lili 7 16.93 17.61 20.39 19.72 21.13 65.89 40.01 83.71 — — — —
lili 8 14.73 15.31 17.73 17.15 18.37 57.29 61.80 79.11 — — — —
utbm 8 21.72 22.05 21.39 20.82 21.16 100.00 65.29 84.76 — — 37.44 153.92
utbm 9 28.26 25.44 21.41 21.35 17.46 91.05 68.94 97.90 — — 38.82 154.06
utbm 10 23.90 22.48 23.09 20.74 15.30 94.62 66.10 97.29 — — 33.61 166.12
ulhk 4 20.86 20.14 19.96 20.04 29.35 91.12 52.40 74.80 39.50 95.29 34.72 93.70
ulhk 5 24.10 23.90 23.96 23.75 28.70 68.04 53.56 47.68 25.68 127.63 28.01 99.13
ulhk 6 30.52 31.56 30.15 29.25 31.94 92.38 64.46 70.43 15.16 164.36 41.54 199.96
nclt 4 15.65 15.72 15.79 15.75 19.98 69.09 62.49 98.46 13.38 184.03 46.43 188.40
nclt 5 16.56 16.60 16.61 16.58 13.54 68.95 67.64 83.34 19.09 184.46 47.83 198.88
nclt 6 15.92 15.84 15.83 15.68 14.72 66.64 76.10 133.25 × × 54.48 195.31
| nclt 7 |     |     |     |     |     | 15.16 |     |     |     |     |     |     |
| ------ | --- | --- | --- | --- | --- | ----- | --- | --- | --- | --- | --- | --- |
16.79 16.87 16.82 16.63 70.24 67.65 81.69 29.50 211.18 56.94 197.71
nclt 8 14.29 14.25 14.32 14.14 7.94 57.03 53.54 57.54 16.30 163.09 53.53 144.95
nclt 9 13.73 13.65 13.60 13.64 10.30 54.82 42.84 68.86 12.79 118.35 46.12 149.45
nclt 10 21.85 21.79 21.78 21.61 20.62 89.65 82.92 130.96 23.13 324.62 83.12 252.68
liosam 1 16.95 14.77 14.65 16.19 15.93 60.60 48.45 84.28 13.47 135.39 24.13 179.44
liosam 2 11.11 11.47 11.52 11.19 19.68 45.27 42.58 99.01 13.09 154.69 20.71 160.66
liosam 3 19.38 16.64 12.00 13.01 12.37 44.26 38.42 64.02 11.32 124.35 40.47 117.25
TABLEVII
MEANTIMECONSUMPTIONINMILISECONDSBYINDIVIDUAL
COMPONENTSWHENPROCESSINGALIDARSCAN
|     |     |     |     |     |     |     |                   |     | FAST-LIO |       | FAST-LIO2 |        |
| --- | --- | --- | --- | --- | --- | --- | ----------------- | --- | -------- | ----- | --------- | ------ |
|     |     |     |     |     |     |     |                   |     |          | Intel | Intel     | ARM    |
|     |     |     |     |     |     |     | Preprocessing     |     | 0.03ms   |       | 0.03ms    | 0.05ms |
|     |     |     |     |     |     |     | Featureextraction |     | 0.90ms   |       | 0ms       | 0ms    |
|     |     |     |     |     |     |     | Stateestimation   |     | 0.99ms   |       | 1.66ms    | 4.75ms |
|     |     |     |     |     |     |     | Mapping           |     | 13.81ms  |       | 0.13ms    | 0.43ms |
|     |     |     |     |     |     |     |                   |     | 15.83ms  |       | 1.82ms    | 5.23ms |
Total
|     |     |     |     |     |     |     | Num.ofpointsused |     |     | 447 |     | 756 756 |
| --- | --- | --- | --- | --- | --- | --- | ---------------- | --- | --- | --- | --- | ------- |
|     |     |     |     |     |     |     | Num.ofthreads    |     |     | 4   |     | 4 2     |
)sm 102
(
em
it101
g
n issec
o rP100
|     |     |     |     |     |     |     | 0                       | 50 100 | 150                      |     | 200 | 250 300 350            |
| --- | --- | --- | --- | --- | --- | --- | ----------------------- | ------ | ------------------------ | --- | --- | ---------------------- |
|     |     |     |     |     |     |     | Intel(FAST-LIO)         |        | Intel(FAST-LIO2)         |     |     | Arm(FAST-LIO2)         |
|     |     |     |     |     |     |     | Intel(FAST-LIO,average) |        | Intel(FAST-LIO2,average) |     |     | Arm(FAST-LIO2,average) |
2.5#105
| Fig.7. Large-scalesceneexperiment. |     |     |     |     |     |     | FAST-LIO    |     |     |     |     |     |
| ---------------------------------- | --- | --- | --- | --- | --- | --- | ----------- | --- | --- | --- | --- | --- |
|                                    |     |     |     |     |     |     | 2 FAST-LIO2 |     |     |     |     |     |
tn
io P1.5
p 1
a M
| FAST-LIOandFAST-LIO2andarebelow0.1ms.Thefeature |     |     |     |     |     |     | 0.5 |     |     |     |     |     |
| ----------------------------------------------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
0
extraction of FAST-LIO is 0.9 ms per scan, which is saved 0 50 100 150 200 250 300 350
Time(s)
| by FAST-LIO2. |                | The feature | extraction  | leads | to fewer   | point |                                                            |     |     |     |     |     |
| ------------- | -------------- | ----------- | ----------- | ----- | ---------- | ----- | ---------------------------------------------------------- | --- | --- | --- | --- | --- |
|               |                |             |             |       |            |       | Fig.8. TheprocessingtimeforeachLiDARscanofFAST-LIOandFAST- |     |     |     |     |     |
| numbers       | than FAST-LIO2 |             | (447 versus | 756), | hence less | time  | LIO2.                                                      |     |     |     |     |     |
spentinstateestimation(0.99msversus1.66ms).Asaresult,
| the overall | odometry | time | of the | two methods | is nevertheless |     |     |     |     |     |     |     |
| ----------- | -------- | ---- | ------ | ----------- | --------------- | --- | --- | --- | --- | --- | --- | --- |
very close (1.92 ms for FAST-LIO versus 1.69 ms for FAST- other hand, the mapping time for FAST-LIO2 is well below
LIO2). The difference between these two methods becomes the sampling period. The overall time for FAST-LIO2 when
|              |         |     |             |         |                |     | processing | 756 points | per scan, | including | both | odometry and |
| ------------ | ------- | --- | ----------- | ------- | -------------- | --- | ---------- | ---------- | --------- | --------- | ---- | ------------ |
| drastic when | looking | at  | the mapping | module, | which includes |     |            |            |           |           |      |              |
map points retrieve and k-d tree building for FAST-LIO, and mapping,is only1.82 ms forthe Intelprocessorand 5.23ms
point insertion, box-wise delete due to map move and tree for the ARM processor.
rebalancing for FAST-LIO2. As can be seen, the averaging Thetimeconsumptionandthenumberofmappointsateach
mapping time per scan for FAST-LIO exceeds 10 ms hence scan are shown in Fig. 8. As can be seen, the processing time
cannot be processed in real-time for this large scene. On the for FAST-LIO2 running on the ARM processor occasionally

16
EulerAngle(/)
200
200
x
|     |     |     |     |     |     |     |     | 0 0       |         |     |     |     | y   |
| --- | --- | --- | --- | --- | --- | --- | --- | --------- | ------- | --- | --- | --- | --- |
|     |     |     |     |     |     |     |     | -200      |         |     |     |     | z   |
|     |     |     |     |     |     |     |     | 50.6 50.8 | 51 51.2 |     |     |     |     |
-200
|     |     |     |     |     |     |     |     | 20 25 | 30 35 | 40  | 45  | 50 55 | 60 65 |
| --- | --- | --- | --- | --- | --- | --- | --- | ----- | ----- | --- | --- | ----- | ----- |
Position(m)
2
x
|     |     |     |     |     |     |     |     | 1   |     |     |     |     | y   |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
z
0
|     |     |     |     |     |     |     |     | 20 25 | 30 35 | 40  | 45  | 50 55 | 60 65 |
| --- | --- | --- | --- | --- | --- | --- | --- | ----- | ----- | --- | --- | ----- | ----- |
AngularVelocity(/=s)
|     |     |     |     |     |     |     |     | 1 0 0 0 1 5 0 0 |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | --------------- | --- | --- | --- | --- | --- |
Fig.9. Theflipexperiment.(a)thesmallscaleUAV;(b)theonboardcamera 1 0 0 0 x
|     |     |     |     |     |     |     |     | 5 0 0 5 0 0 |     |     |     |     | y   |
| --- | --- | --- | --- | --- | --- | --- | --- | ----------- | --- | --- | --- | --- | --- |
showingfirstpersonview(FPV)imagesduringtheflip;(c)thethirdperson 0 z
|             |                   |     |           |               |     |          |      | 0 5 0.6 50.8 | 51 51.2 |               |     |       |       |
| ----------- | ----------------- | --- | --------- | ------------- | --- | -------- | ---- | ------------ | ------- | ------------- | --- | ----- | ----- |
| view images | of the UAV during | the | flip; (d) | the estimated |     | UAV pose | with |              |         |               |     |       |       |
|             |                   |     |           |               |     |          |      | 20 25        | 30 35   | 40            | 45  | 50 55 | 60 65 |
| FAST-LIO2.  |                   |     |           |               |     |          |      |              |         | Velocity(m=s) |     |       |       |
1
x
|     |     |     |     |     |     |     |     | 0   |     |     |     |     | y   |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
|     |     |     |     |     |     |     |     | -1  |     |     |     |     | z   |
-2
|     |     |     |     |     |     |     |     | 20 25 | 30 35 | 40  | 45  | 50 55 | 60 65 |
| --- | --- | --- | --- | --- | --- | --- | --- | ----- | ----- | --- | --- | ----- | ----- |
Time(s)
|     |     |     |     |     |     |     |     | Fig. 11. The | attitude, position, | angular velocity |     | and linear | velocity in the |
| --- | --- | --- | --- | --- | --- | --- | --- | ------------ | ------------------- | ---------------- | --- | ---------- | --------------- |
UAVflipexperiments.
Fig.10. Theactualenvironmentandthe3DmapbuiltbyFAST-LIO2during
theflip.
exceedsthesamplingperiod10ms,butthisoccurredveryfew
| and the | average processing | time    | is      | well | below | the sampling |     |     |     |     |     |     |     |
| ------- | ------------------ | ------- | ------- | ---- | ----- | ------------ | --- | --- | --- | --- | --- | --- | --- |
| period. | The occasional     | timeout | usually |      | does  | not affect   | a   |     |     |     |     |     |     |
subsequentcontrollersincetheIMUpropagatedstateestimate
| could be       | used during this | short     | period. | On  | the Intel  | processor, |     |              |                 |              |     |                 |          |
| -------------- | ---------------- | --------- | ------- | --- | ---------- | ---------- | --- | ------------ | --------------- | ------------ | --- | --------------- | -------- |
| the processing | time for         | FAST-LIO2 |         | is  | always     | below      | the |              |                 |              |     |                 |          |
|                |                  |           |         |     |            |            |     | Fig. 12. The | mapping results | of FAST-LIO2 | in  | the fast motion | handheld |
| sampling       | period. On the   | other     | hand,   | the | processing | time       | for | experiment.  |                 |              |     |                 |          |
FAST-LIOquicklygrowsabovethesamplingperiodduetothe
| growing | number of map | points. | Notice | that | the | considerably |     |     |     |     |     |     |     |
| ------- | ------------- | ------- | ------ | ---- | --- | ------------ | --- | --- | --- | --- | --- | --- | --- |
reduced processing time for FAST-LIO2 is achieved even controller [62] that takes state feedback from the FAST-LIO2.
at a much higher number of map points. Since FAST-LIO The pose estimated by FAST-LIO2 is shown in Fig. 9 (d),
only retains map points within its current FoV, the number which agrees well with the actual UAV pose. The real-time
could drop if the LiDAR faces a new area containing few mapping of the environment is shown in Fig. 10. In addition,
previously sampled map points. Even with fewer map points, Fig.11showstheposition,attitude,angularvelocity,andlinear
the processing time for FAST-LIO is still much higher, as velocity during the experiments. The average and maximum
|          |                  |       |          |     |        |       |     | angular velocity | during | the flip reaches |     | 912 deg/s | and 1198 |
| -------- | ---------------- | ----- | -------- | --- | ------ | ----- | --- | ---------------- | ------ | ---------------- | --- | --------- | -------- |
| analyzed | above. Moreover, | since | FAST-LIO |     | builds | a new | k-d |                  |        |                  |     |           |          |
tree at every step, the building time has a time complexity deg/s, respectively (from 50.8 s to 51.2 s). FAST-LIO2 takes
O(nlogn) [40] where n is the number of map points in the only 2.01 ms on average per scan, which suffices the real-
current FoV. This is why the processing time for FAST-LIO time requirement of controllers. By providing high-accuracy
is almost linearly correlated to the map size. In contrast, the odometry and a high-resolution 3D map of the environment
ikd-Tree at 100 Hz, FAST-LIO2 is very suitable for a robots’ real-
| incremental | updates of | our |     | has a | time complexity |     | of  |     |     |     |     |     |     |
| ----------- | ---------- | --- | --- | ----- | --------------- | --- | --- | --- | --- | --- | --- | --- | --- |
O(logn), leading to a much slower increment in processing time control and obstacle avoidance. For example, our prior
time over map size. work [63] demonstrated the application of FAST-LIO2 on an
2) Aggressive UAV Flight Experiment: In order to show autonomous UAV avoiding dynamic small objects (down to 9
theapplicationofFAST-LIO2inmobileroboticplatforms,we mm) in complex indoor and outdoor environments.
deployasmall-scalequadrotorUAVcarryingtheLivoxAVIA 3) Fast MotionHandheld Experiment: Here wetest FAST-
LiDAR sensor and conduct an aggressive flip experiment as LIO2 in a challenging fast motion with large velocity and
shown in Fig. 9. In this experiment, the UAV first takes off angular velocity. The sensor is held on hands while rushing
fromthegroundandhoversattheheightof1.2mforawhile, backandforthonafootbridge(seeFig.12).Fig.13 showsthe
thenitperformsaquickflip,afterwhichitreturnstothehover attitude, position, angular velocity, and linear velocity in the
flight under the control of an on-manifold model predictive fastmotionhandheldexperiments.Itisseenthatthemaximum

17
EulerAngle(/) well in these vegetation environments. Many fine structures
200
x such as tree crowns, lane marks on the road, and road curbs
0 y
can be clearly seen. Fig. 14 also shows the flight trajectories
z
-200 computed by FAST-LIO2. We have visually compared these
0 10 20 30 40 50 60 70
Position(m) trajectorieswiththetrajectoriesestimatedbytheUAVonboard
30 x GPS/IMU navigation, and they show good agreement. Due
20 y
10 z to technical difficulties, the GPS trajectories are not available
0
hereforquantitativeevaluation.Finally,theaverageprocessing
0 10 20 30 40 50 60 70
AngularVelocity(/=s) time per scan for these three environments is 19.6 ms, 23.9
100
x ms, and 23.7 ms, respectively. It should be noted that the
0 y
z LILI-OM fails in all these three data sequences because the
-100
0 10 20 30 40 50 60 70 extracted features are too few when facing the ground.
Velocity(m=s)
10
x VIII. CONCLUSION
0 y
z This paper proposed FAST-LIO2, a direct and robust LIO
-10
0 10 20 30 40 50 60 70 framework significantly faster than the current state-of-the-
Time(s)
art LIO algorithms while achieving highly competitive or
Fig.13. Theattitude,position,angularvelocityandlinearvelocityinthefast
motionhandheldexperiments. better accuracy in various datasets. The gain in speed is due
to removing the feature extraction module and the highly
efficient mapping. A novel incremental k-d tree (ikd-Tree)
data structure, which supports dynamically point insertion,
delete and parallel rebuilding, is developed and validated. A
large amount of experiments in open datasets shows that the
proposed ikd-Tree can achieve the best overall performance
among the state-of-the-art data structure for kNN search in
LiDAR odometry. As a result of the mapping efficiency, the
accuracy and the robustness in fast motion and sparse scenes
are also increasedby utilizing more points inthe odometry. A
further benefit of FAST-LIO2 is that it is naturally adaptable
to different LiDARs due to the removal of feature extraction,
which has to be carefully designed for different LiDARs
according to their respective scanning pattern and density.
Fig.14. Real-timemappingresultswithFAST-LIO2forairbornemapping.
ThedataiscollectedintheHongKongWetlandParkbyaUAVwithadown- ACKNOWLEDGEMENT
facingLivoxAviaLiDAR.Theflightheightsare30m(a),30m(b)and50
ThisprojectissupportedbyDJIunderthegrant200009538.
m(c).
The authors gratefully acknowledge DJI for the fund support,
and Livox Technology for the equipment support during
velocity reaches 7 m/s and angular velocity varies around
the whole work. The authors would like to thank Ambit-
±100deg/s.InordertoshowtheperformanceofFAST-LIO2,
Geospatial for the helps in the outdoor aerial experiment.
the experiment starts and ends at the same point. The end-to-
The authors also appreciate Zheng Liu, Guozheng Lu, and
end error in this experiment is less than 0.06 m (see Fig. 13)
Fangcheng Zhu for the helpful discussions.
while the total trajectory length is 81 m.
APPENDIX
C. Outdoor Aerial Experiment The detail information about all 37 sequences used in
One important application of 3D LiDARs is airborne map- Section. VI are listed in Table. VIII.
ping.InordertovalidateFAST-LIO2forthispossibleapplica-
tion,anaerialexperimentisconducted.AlargerUAVcarrying REFERENCES
our LiDAR sensor is deployed. The UAV is equipped with [1] C.Forster,Z.Zhang,M.Gassner,M.Werlberger,andD.Scaramuzza,
GPS, IMU, and other flight avionics and can perform auto- “Svo:Semidirectvisualodometryformonocularandmulticamerasys-
tems,” IEEE Transactions on Robotics, vol. 33, no. 2, pp. 249–265,
matic waypoints following based on the onboard GPS/IMU
2016.
navigation. Note that the UAV-equipped GPS and IMU are [2] C. Forster, L. Carlone, F. Dellaert, and D. Scaramuzza, “On-manifold
only used for the UAV navigation, but not for FAST-LIO2, preintegrationforreal-timevisual–inertialodometry,”IEEETransactions
onRobotics,vol.33,no.1,pp.1–21,2016.
which uses data only from the LiDAR sensor. The LiDAR
[3] T.Qin,P.Li,andS.Shen,“Vins-mono:Arobustandversatilemonocular
scan rate is set to 10 Hz in this experiment. A few flights are visual-inertialstateestimator,”IEEETransactionsonRobotics,vol.34,
conductedinseverallocationsintheHongKongWetlandPark no.4,pp.1004–1020,2018.
[4] C.Campos,R.Elvira,J.J.G.Rodr´ıguez,J.M.Montiel,andJ.D.Tardo´s,
at Nan Sang Wai, Hong Kong. The real-time mapping results
“Orb-slam3:Anaccurateopen-sourcelibraryforvisual,visual–inertial,
are shown in Fig. 14. It is seen that FAST-LIO2 works quite andmultimapslam,”IEEETransactionsonRobotics,2021.

18
TABLEVIII inclutteredenvironments,”JournalofFieldRobotics,vol.36,no.4,pp.
| DETAILSOFALLTHESEQUENCESFORTHEBENCHMARK |     |     |     |     |     | 710–733,2019. |     |     |     |     |     |     |     |
| --------------------------------------- | --- | --- | --- | --- | --- | ------------- | --- | --- | --- | --- | --- | --- | --- |
[14] D.Wang,C.Watkins,andH.Xie,“Memsmirrorsforlidar:Areview,”
Micromachines,vol.11,no.5,p.456,2020.
|     |     |     | Duration |     | Distance |     |     |     |     |     |     |     |     |
| --- | --- | --- | -------- | --- | -------- | --- | --- | --- | --- | --- | --- | --- | --- |
Name [15] Z. Liu, F. Zhang, and X. Hong, “Low-cost retina-like robotic lidars
|        |              |     | (min:sec) |      | (km) |       |                    |     |            |     |           |              |     |
| ------ | ------------ | --- | --------- | ---- | ---- | ----- | ------------------ | --- | ---------- | --- | --------- | ------------ | --- |
|        |              |     |           |      |      | based | on incommensurable |     | scanning,” |     | IEEE/ASME | Transactions | on  |
| lili 1 | FR-IOSB-Tree |     |           | 2:58 | 0.36 |       |                    |     |            |     |           |              |     |
Mechatronics,pp.1–1,2021.
| lili 2 | FR-IOSB-Long |     |     | 6:00 | 1.16 |             |        |        |              |         |         |                |       |
| ------ | ------------ | --- | --- | ---- | ---- | ----------- | ------ | ------ | ------------ | ------- | ------- | -------------- | ----- |
|        |              |     |     |      |      | [16] J. Lin | and F. | Zhang, | “Loam livox: | A fast, | robust, | high-precision | lidar |
lili 3 FR-IOSB-Short 4:39 0.49 odometryandmappingpackageforlidarsofsmallfov,”in2020IEEE
lili 4 KA-URBAN-Campus-1 5:58 0.50 InternationalConferenceonRoboticsandAutomation(ICRA). IEEE,
| lili 5 | KA-URBAN-Campus-2  |     |     | 2:07  | 0.20 | 2020,pp.3126–3131. |        |        |              |          |                  |     |        |
| ------ | ------------------ | --- | --- | ----- | ---- | ------------------ | ------ | ------ | ------------ | -------- | ---------------- | --- | ------ |
| lili 6 | KA-URBAN-Schloss-1 |     |     | 10:37 | 0.65 |                    |        |        |              |          |                  |     |        |
|        |                    |     |     |       |      | [17] K. Li,        | M. Li, | and U. | D. Hanebeck, | “Towards | high-performance |     | solid- |
| lili 7 | KA-URBAN-Schloss-2 |     |     | 12:17 | 1.10 |                    |        |        |              |          |                  |     |        |
state-lidar-inertialodometryandmapping,”IEEERoboticsandAutoma-
| lili 8 | KA-URBAN-East |     |     | 20:52 | 3.70 |     |     |     |     |     |     |     |     |
| ------ | ------------- | --- | --- | ----- | ---- | --- | --- | --- | --- | --- | --- | --- | --- |
tionLetters,vol.6,no.3,pp.5167–5174,2021.
| utbm 1 | 20180713 |     |     | 16:59 | 5.03 |     |     |     |     |     |     |     |     |
| ------ | -------- | --- | --- | ----- | ---- | --- | --- | --- | --- | --- | --- | --- | --- |
utbm 2 [18] J.LinandF.Zhang,“Afast,complete,pointcloudbasedloopclosurefor
20180716 15:59 4.99 lidarodometryandmapping,”arXivpreprintarXiv:1909.11811,2019.
| utbm 3 | 20180717 |     |     | 15:59 | 4.99 |               |                 |       |         |                   |     |                  |          |
| ------ | -------- | --- | --- | ----- | ---- | ------------- | --------------- | ----- | ------- | ----------------- | --- | ---------------- | -------- |
|        |          |     |     |       |      | [19] H. Wang, | C.              | Wang, | and L.  | Xie, “Lightweight |     | 3-d localization | and      |
| utbm 4 | 20180718 |     |     | 16:39 | 5.00 |               |                 |       |         |                   |     |                  |          |
|        |          |     |     |       |      | mapping       | for solid-state |       | lidar,” | IEEE Robotics     | and | Automation       | Letters, |
| utbm 5 | 20180720 |     |     | 16:45 | 4.99 |               |                 |       |         |                   |     |                  |          |
vol.6,no.2,pp.1801–1807,2021.
| utbm 6 | 20190110 |     |     | 10:59 | 3.49 |     |     |     |     |     |     |     |     |
| ------ | -------- | --- | --- | ----- | ---- | --- | --- | --- | --- | --- | --- | --- | --- |
utbm 7 20190412 12:11 4.82 [20] Z. Liu and F. Zhang, “Balm: Bundle adjustment for lidar mapping,”
utbm 8 20180719 15:26 4.98 IEEE Robotics and Automation Letters, vol. 6, no. 2, pp. 3184–3191,
2021.
| utbm 9  | 20190131 |     |     | 16:00 | 6.40 |                  |     |          |        |             |       |      |             |
| ------- | -------- | --- | --- | ----- | ---- | ---------------- | --- | -------- | ------ | ----------- | ----- | ---- | ----------- |
|         |          |     |     |       |      | [21] C. Forster, | M.  | Pizzoli, | and D. | Scaramuzza, | “Svo: | Fast | semi-direct |
| utbm 10 | 20190418 |     |     | 11:59 | 5.11 |                  |     |          |        |             |       |      |             |
monocularvisualodometry,”in2014IEEEinternationalconferenceon
| ulhk 1 | HK-Data20190316-1 |     |     | 2:55 | 0.23 |     |     |     |     |     |     |     |     |
| ------ | ----------------- | --- | --- | ---- | ---- | --- | --- | --- | --- | --- | --- | --- | --- |
ulhk 2 HK-Data20190426-1 2:30 0.55 roboticsandautomation(ICRA). IEEE,2014,pp.15–22.
ulhk 3 HK-Data20190317 5:18 0.62 [22] W. Xu and F. Zhang, “Fast-lio: A fast, robust lidar-inertial odometry
ulhk 4 HK-Data20190117 5:18 0.60 package by tightly-coupled iterated kalman filter,” IEEE Robotics and
AutomationLetters,pp.1–1,2021.
| ulhk 5 | HK-Data20190316-2 |     |     | 6:05 | 0.66 |               |     |           |        |       |          |             |          |
| ------ | ----------------- | --- | --- | ---- | ---- | ------------- | --- | --------- | ------ | ----- | -------- | ----------- | -------- |
|        |                   |     |     |      |      | [23] J. Zhang | and | S. Singh, | “Loam: | Lidar | odometry | and mapping | in real- |
| ulhk 6 | HK-Data20190426-2 |     |     | 4:20 | 0.74 |               |     |           |        |       |          |             |          |
nclt 1 20120118 93:53 6.60 time.”inRobotics:ScienceandSystems,vol.2,no.9,2014.
nclt 2 20120122 87:19 6.36 [24] G. C. Sharp, S. W. Lee, and D. K. Wehe, “Icp registration using
nclt 3 20120202 98:37 6.45 invariantfeatures,”IEEETransactionsonPatternAnalysisandMachine
nclt 4 20120115 111:46 4.01 Intelligence,vol.24,no.1,pp.90–102,2002.
nclt 5 20120429 43:17 1.86 [25] K.-L. Low, “Linear least-squares optimization for point-to-plane icp
nclt 6 20120511 84:32 3.13 surfaceregistration,”ChapelHill,UniversityofNorthCarolina,vol.4,
| nclt 7 | 20120615 |     |     | 55:10 | 1.62 | no.10,pp.1–3,2004. |     |     |     |     |     |     |     |
| ------ | -------- | --- | --- | ----- | ---- | ------------------ | --- | --- | --- | --- | --- | --- | --- |
nclt 8 20121201 75:50 2.27 [26] A. Segal, D. Haehnel, and S. Thrun, “Generalized-icp.” in Robotics:
nclt 9 20130110 17:02 0.26 scienceandsystems,vol.2,no.4. Seattle,WA,2009,p.435.
nclt 10 20130405 69:06 1.40 [27] T.ShanandB.Englot,“Lego-loam:Lightweightandground-optimized
| liosam | 1 park   |     |     | 9:11  | 0.66 |                         |             |                 |       |                   |                        |                |                |
| ------ | -------- | --- | --- | ----- | ---- | ----------------------- | ----------- | --------------- | ----- | ----------------- | ---------------------- | -------------- | -------------- |
|        |          |     |     |       |      | lidar                   | odometry    | and mapping     |       | on variable       | terrain,”              | in 2018        | IEEE/RSJ       |
| liosam | 2 garden |     |     | 5:58  | 0.46 |                         |             |                 |       |                   |                        |                |                |
|        |          |     |     |       |      | International           |             | Conference      | on    | Intelligent       | Robots                 | and Systems    | (IROS).        |
| liosam | 3 campus |     |     | 16:26 | 1.44 | IEEE,2018,pp.4758–4765. |             |                 |       |                   |                        |                |                |
|        |          |     |     |       |      | [28] A.                 | Tagliabue,  | J. Tordesillas, |       | X. Cai,           | A. Santamaria-Navarro, |                | J. P.          |
|        |          |     |     |       |      | How,                    | L. Carlone, | and             | A.-a. | Agha-mohammadi,   |                        | “Lion:         | Lidar-inertial |
|        |          |     |     |       |      | observability-aware     |             | navigator       |       | for vision-denied |                        | environments,” | arXiv          |
[5] R.Newcombe,“Densevisualslam,”Ph.D.dissertation,ImperialCollege
preprintarXiv:2102.03443,2021.
London,2012.
[29] H.Ye,Y.Chen,andM.Liu,“Tightlycoupled3dlidarinertialodometry
[6] M. Meilland, C. Barat, and A. Comport, “3d high dynamic range and mapping,” in 2019 International Conference on Robotics and
densevisualslamanditsapplicationtoreal-timeobjectre-lighting,”in
|     |     |     |     |     |     | Automation(ICRA). |     |     | IEEE,2019,pp.3144–3150. |     |     |     |     |
| --- | --- | --- | --- | --- | --- | ----------------- | --- | --- | ----------------------- | --- | --- | --- | --- |
2013IEEEInternationalSymposiumonMixedandAugmentedReality
[30] T.Shan,B.Englot,D.Meyers,W.Wang,C.Ratti,andD.Rus,“Lio-sam:
| (ISMAR). | IEEE,2013,pp.143–152. |     |     |     |     |                 |     |       |          |          |               |     |           |
| -------- | --------------------- | --- | --- | --- | --- | --------------- | --- | ----- | -------- | -------- | ------------- | --- | --------- |
|          |                       |     |     |     |     | Tightly-coupled |     | lidar | inertial | odometry | via smoothing | and | mapping,” |
[7] M.Bloesch,J.Czarnowski,R.Clark,S.Leutenegger,andA.J.Davison,
|                    |     |            |             |                |           | in 2020 | IEEE/RSJ | International |     | Conference | on  | Intelligent | Robots and |
| ------------------ | --- | ---------- | ----------- | -------------- | --------- | ------- | -------- | ------------- | --- | ---------- | --- | ----------- | ---------- |
| “Codeslam—learning |     | a compact, | optimisable | representation | for dense |         |          |               |     |            |     |             |            |
visualslam,”inProceedingsoftheIEEEconferenceoncomputervision Systems(IROS),2020,pp.5135–5142.
[31] C.Qin,H.Ye,C.E.Pranata,J.Han,S.Zhang,andM.Liu,“Lins:A
andpatternrecognition,2018,pp.2560–2568.
lidar-inertialstateestimatorforrobustandefficientnavigation,”in2020
| [8] C. Kerl, | J. Sturm, | and D. Cremers,        | “Dense | visual     | slam for rgb-d |      |               |            |     |             |     |            |         |
| ------------ | --------- | ---------------------- | ------ | ---------- | -------------- | ---- | ------------- | ---------- | --- | ----------- | --- | ---------- | ------- |
|              |           |                        |        |            |                | IEEE | International | Conference |     | on Robotics | and | Automation | (ICRA). |
| cameras,”    | in 2013   | IEEE/RSJ International |        | Conference | on Intelligent |      |               |            |     |             |     |            |         |
IEEE,2020,pp.8899–8906.
| RobotsandSystems. |     | IEEE,2013,pp.2100–2106. |     |     |     |     |     |     |     |     |     |     |     |
| ----------------- | --- | ----------------------- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
[9] S.Thrun,M.Montemerlo,H.Dahlkamp,D.Stavens,A.Aron,J.Diebel, [32] M. Kaess, H. Johannsson, R. Roberts, V. Ila, J. J. Leonard, and
P.Fong,J.Gale,M.Halpenny,G.Hoffmann,etal.,“Stanley:Therobot F.Dellaert,“isam2:Incrementalsmoothingandmappingusingthebayes
tree,”TheInternationalJournalofRoboticsResearch,vol.31,no.2,pp.
thatwonthedarpagrandchallenge,”JournaloffieldRobotics,vol.23,
216–235,2012.
no.9,pp.661–692,2006.
|                 |            |             |     |                    |           | [33] K. Koide, | M.  | Yokozuka, | S. Oishi, | and | A. Banno, | “Voxelized | gicp for |
| --------------- | ---------- | ----------- | --- | ------------------ | --------- | -------------- | --- | --------- | --------- | --- | --------- | ---------- | -------- |
| [10] C. Urmson, | J. Anhalt, | D. Bagnell, | C.  | Baker, R. Bittner, | M. Clark, |                |     |           |           |     |           |            |          |
J.Dolan,D.Duggins,T.Galatali,C.Geyer,etal.,“Autonomousdriving fast and accurate 3d point cloud registration,” EasyChair Preprint, no.
| inurbanenvironments:Bossandtheurbanchallenge,”JournalofField |     |     |     |     |     | 2703,2020. |     |     |     |     |     |     |     |
| ------------------------------------------------------------ | --- | --- | --- | --- | --- | ---------- | --- | --- | --- | --- | --- | --- | --- |
Robotics,vol.25,no.8,pp.425–466,2008. [34] P. Biber and W. Straßer, “The normal distributions transform: A new
approachtolaserscanmatching,”inProceedings2003IEEE/RSJInter-
[11] J.Levinson,J.Askeland,J.Becker,J.Dolson,D.Held,S.Kammel,J.Z.
nationalConferenceonIntelligentRobotsandSystems(IROS2003)(Cat.
Kolter,D.Langer,O.Pink,V.Pratt,etal.,“Towardsfullyautonomous
driving: Systems and algorithms,” in 2011 IEEE Intelligent Vehicles No.03CH37453),vol.3. IEEE,2003,pp.2743–2748.
Symposium(IV). IEEE,2011,pp.163–168. [35] M.Magnusson,“Thethree-dimensionalnormal-distributionstransform:
[12] S.Liu,M.Watterson,K.Mohta,K.Sun,S.Bhattacharya,C.J.Taylor, an efficient representation for registration, surface analysis, and loop
detection,”Ph.D.dissertation,O¨rebrouniversitet,2009.
andV.Kumar,“Planningdynamicallyfeasibletrajectoriesforquadrotors
usingsafeflightcorridorsin3-dcomplexenvironments,”IEEERobotics [36] M.Magnusson,A.Nuchter,C.Lorken,A.J.Lilienthal,andJ.Hertzberg,
andAutomationLetters,vol.2,no.3,pp.1688–1695,2017. “Evaluation of 3d registration reliability and speed-a comparison of
[13] F. Gao, W. Wu, W. Gao, and S. Shen, “Flying on point clouds: icp and ndt,” in 2009 IEEE International Conference on Robotics and
Onlinetrajectorygenerationandautonomousnavigationforquadrotors Automation. IEEE,2009,pp.3907–3912.

19
[37] A.Guttman,“R-trees:Adynamicindexstructureforspatialsearching,” [62] G. Lu, W. Xu, and F. Zhang, “Model predictive control for trajectory
inProceedingsofthe1984ACMSIGMODinternationalconferenceon trackingondifferentiablemanifolds,”arXivpreprintarXiv:2106.15233,
Managementofdata,1984,pp.47–57. 2021.
[38] N.Beckmann,H.-P.Kriegel,R.Schneider,andB.Seeger,“Ther*-tree: [63] F. Kong, W. Xu, and F. Zhang, “Avoiding dynamic small obstacles
An efficient and robust access method for points and rectangles,” in withonboardsensingandcomputatingonaerialrobots,”arXivpreprint
Proceedings of the 1990 ACM SIGMOD international conference on arXiv:2103.00406,2021.
Managementofdata,1990,pp.322–331.
[39] D. Meagher, “Geometric modeling using octree encoding,” Computer
graphicsandimageprocessing,vol.19,no.2,pp.129–147,1982.
[40] J.L.Bentley,“Multidimensionalbinarysearchtreesusedforassociative
searching,” Communications of the ACM, vol. 18, no. 9, pp. 509–517,
1975.
[41] J. H. Friedman, J. L. Bentley, and R. A. Finkel, “an algorithm for
findingbestmatchesinlogarithmicexpectedtime,”ACMTransactions
onMathematicalSoftware(TOMS),vol.3,no.3,pp.209–226,1977.
[42] J.L.Vermeulen,A.Hillebrand,andR.Geraerts,“Acomparativestudy
of k-nearest neighbour techniques in crowd simulation,” Computer
AnimationandVirtualWorlds,vol.28,no.3-4,p.e1775,2017.
[43] J. Elseberg, S. Magnenat, R. Siegwart, and A. Nu¨chter, “Comparison
of nearest-neighbor-search strategies and implementations for efficient
shaperegistration,”JournalofSoftwareEngineeringforRobotics,vol.3,
no.1,pp.2–12,2012.
[44] S.AryaandD.Mount,“Ann:libraryforapproximatenearestneighbor
searching,” in Proceedings of IEEE CGC Workshop on Computational
Geometry,Providence,RI,1998.
[45] M. Muja and D. G. Lowe, “Fast approximate nearest neighbors with
automatic algorithm configuration.” VISAPP (1), vol. 2, no. 331-340,
p.2,2009.
[46] W. Hunt, W. R. Mark, and G. Stoll, “Fast kd-tree construction with
an adaptive error-bounded heuristic,” in 2006 IEEE Symposium on
InteractiveRayTracing. IEEE,2006,pp.81–88.
[47] S.Popov,J.Gunther,H.-P.Seidel,andP.Slusallek,“Experienceswith
streaming construction of sah kd-trees,” in 2006 IEEE Symposium on
InteractiveRayTracing. IEEE,2006,pp.89–94.
[48] M.Shevtsov,A.Soupikov,andA.Kapustin,“Highlyparallelfastkd-tree
construction for interactive ray tracing of dynamic scenes,” Computer
GraphicsForum,vol.26,no.3,pp.395–404,2007.
[49] K.Zhou,Q.Hou,R.Wang,andB.Guo,“Real-timekd-treeconstruction
ongraphicshardware,”ACMTransactionsonGraphics,vol.27,no.5,
pp.1–11,2008.
[50] I.GalperinandR.L.Rivest,“Scapegoattrees.”inSODA,vol.93,1993,
pp.165–174.
[51] J. L. Bentley and J. B. Saxe, “Decomposable searching problems i:
Static-to-dynamictransformation,”J.algorithms,vol.1,no.4,pp.301–
358,1980.
[52] M. H. Overmars, The design of dynamic data structures. Springer
Science&BusinessMedia,1987,vol.156.
[53] O. Procopiuc, P. K. Agarwal, L. Arge, and J. S. Vitter, “Bkd-tree: A
dynamic scalable kd-tree,” in International Symposium on Spatial and
TemporalDatabases. Springer,2003,pp.46–65.
[54] J. L. Blanco and P. K. Rai, “nanoflann: a C++ header-only fork of
FLANN, a library for nearest neighbor (NN) with kd-trees,” https://
github.com/jlblancoc/nanoflann(v1.3.2),2014.
[55] D. He, W. Xu, and F. Zhang, “Embedding manifold structures into
kalmanfilters,”arXivpreprintarXiv:2102.03804,2021.
[56] P.Chanzy,L.Devroye,andC.Zamora-Cura,“Analysisofrangesearch
forrandomkdtrees,”Actainformatica,vol.37,no.4-5,pp.355–383,
2001.
[57] Z.Yan,L.Sun,T.Krajnik,andY.Ruichek,“EUlong-termdatasetwith
multiple sensors for autonomous driving,” in Proceedings of the 2020
IEEE/RSJ International Conference on Intelligent Robots and Systems
(IROS),2020.
[58] W. Wen, Y. Zhou, G. Zhang, S. Fahandezh-Saadi, X. Bai, W. Zhan,
M.Tomizuka,andL.-T.Hsu,“Urbanloco:afullsensorsuitedatasetfor
mappingandlocalizationinurbanscenes,”in2020IEEEInternational
Conference on Robotics and Automation (ICRA). IEEE, 2020, pp.
2310–2316.
[59] N. Carlevaris-Bianco, A. K. Ushani, and R. M. Eustice, “University
of michigan north campus long-term vision and lidar dataset,” The
International Journal of Robotics Research, vol. 35, no. 9, pp. 1023–
1035,2016.
[60] G.Barend,L.Bruno,L.Mateusz,W.Adam,K.Menelaos,andF.Vis-
sarion, “Boost geometry library,” https://www.boost.org/doc/libs/1 65
1/libs/geometry/,September2017.
[61] R. B. Rusu and S. Cousins, “3d is here: Point cloud library (pcl),” in
2011IEEEinternationalconferenceonroboticsandautomation. IEEE,
2011,pp.1–4.