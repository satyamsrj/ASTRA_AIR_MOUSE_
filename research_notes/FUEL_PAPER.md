IEEEROBOTICSANDAUTOMATIONLETTERS.PREPRINTVERSION.ACCEPTEDDECEMBER,2020 1
FUEL: Fast UAV Exploration using Incremental
Frontier Structure and Hierarchical Planning
Boyu Zhou, Yichen Zhang, Xinyi Chen and Shaojie Shen
Abstract—Autonomous exploration is a fundamental problem
for various applications of unmanned aerial vehicles(UAVs).
Existing methods, however, were demonstrated to insufficient
exploration rate, due to the lack of efficient global coverage,
conservative motion plans and low decision frequencies. In this
paper,weproposeFUEL,ahierarchicalframeworkthatcansup-
port Fast UAV ExpLoration in complex unknown environments.
We maintain crucial information in the entire space required by
exploration planning by a frontier information structure (FIS),
whichcanbe updatedincrementallywhenthe spaceisexplored.
Supported by the FIS, a hierarchical planner plans exploration
motionsinthreesteps,whichfindefficientglobalcoveragepaths,
refine a local set of viewpoints and generate minimum-time (a) Aclutteredenvironmentfortheexplorationtests.
trajectories in sequence. We present extensive benchmark and
real-world tests, in which our method completes the exploration
tasks with unprecedented efficiency (3-8 times faster) compared
to state-of-the-art approaches. Our method will be made open
source to benefit the community1.
Index Terms—Aerial Systems: Applications; Aerial Systems:
Perception and Autonomy; Motion and Path Planning
I. INTRODUCTION
UNMANNED aerial vehicles, especially quadrotors have
gained widespread popularity in various applications,
such as inspection, precision agriculture, and search and
rescue. Among the tasks, autonomous exploration, in which (b) Theonlinebuiltmapandexecutedtrajectory.
the vehicle explores and maps the unknown environment to Fig. 1. A quadrotor autonomous exploration test conducted in a complex
indoorscene.Videooftheexperimentsisavailableat:https://www.youtube.
gather information, is a fundamental component.
com/watch?v= dGgZUrWk-8.
Various exploration planning methods have been proposed
in recent years, with some real-world experiments presented
however, disallows quadrotors to fully exploit their dynamic
[1]–[4]. However, most of them demonstrate a low/medium
capability to fulfill the missions. Last but not least, many
exploration rate, which is unsatisfactory for many large-scale
methods suffer from high computational overhead and can
real-world applications. First of all, many existing planners
not respond quickly and frequently to environmental changes.
planexploringmotionsingreedymanners,suchasmaximizing
However, to enable faster exploration, it is desirable to replan
the immediate information gain, or navigating to the closest
new motions immediately whenever new information of the
unknown region. The greedy strategies ignore global opti-
environment is available.
mality and therefore result in low overall efficiency. Besides,
most methods generate rather conservative motions in order Motivated by the above facts, this paper proposes FUEL,
to guarantee information gain and safety simultaneously in a hierarchical framework that can support Fast UAV
previously unknown environments. Low-speed exploration, ExpLorationincomplexenvironments.Weintroduceafrontier
information structure (FIS), which contains essential informa-
Manuscript received: October, 15, 2020; Accepted December, 13, 2020. tion in the entire space required by exploration planning. The
ThispaperwasrecommendedforpublicationbyEditorPaulinePoundsupon structure can be updated efficiently and incrementally when
evaluation of the Associate Editor and Reviewers’ comments. This work
new information is collected, so it is capable of supporting
wassupportedbyResearchGrantsCouncil(RGC)projectno.16213717,ITC
project no.ITT/027/19GP, HDJI lab. All authors are with the Department of high-frequency planning. Based on the FIS, a hierarchical
ElectronicandComputerEngineering,HongKongUniversityofScienceand planner generates exploring motion in three coarse-to-fine
Technology, Hong Kong, China. {bzhouai, yzhangec, xchencq,
eeshaojie}@connect.ust.hk.DigitalObjectIdentifier(DOI):seetop steps. It starts by finding a global exploration tour that is op-
ofthispage. timal in the context of accumulated environment information.
1Tobereleasedathttps://github.com/HKUST-Aerial-Robotics/FUEL
Then, viewpoints on a local segment of the tour are refined,
further improving the exploration rate. Finally, a safe, dynam-
©2020IEEE.Personaluseofthismaterialispermitted.PermissionfromIEEEmustbeobtainedforallotheruses.
0202
ceD
62
]OR.sc[
2v16511.0102:viXra

2 IEEEROBOTICSANDAUTOMATIONLETTERS.PREPRINTVERSION.ACCEPTEDDECEMBER,2020
| ically feasible |                | and minimum-time |                  |             | trajectory   | is            | generated.       | The  |     |     |     |     |     |     |     |
| --------------- | -------------- | ---------------- | ---------------- | ----------- | ------------ | ------------- | ---------------- | ---- | --- | --- | --- | --- | --- | --- | --- |
| planner         | produces       | not              | only efficient   |             | global       | coverage      | paths,           | but  |     |     |     |     |     |     |     |
| also safe       | and            | agile            | local maneuvers. |             | Moreover,    |               | the planner      |      |     |     |     |     |     |     |     |
| is triggered    | whenever       |                  | unvisited        | regions     |              | are explored, | so               | that |     |     |     |     |     |     |     |
| the quadrotor   |                | always           | responds         | promptly    |              | to any        | environmental    |      |     |     |     |     |     |     |     |
| changes,        | leading        | to               | consistently     | fast        | exploration. |               |                  |      |     |     |     |     |     |     |     |
| We compare      |                | our              | method           | with        | classic      | and           | state-of-the-art |      |     |     |     |     |     |     |     |
| methods         | in simulation. |                  | Results          |             | show         | that in       | all cases        | our  |     |     |     |     |     |     |     |
| method          | achieves       | complete         |                  | exploration |              | in much       | shorter          | time |     |     |     |     |     |     |     |
(3-8timesfaster).What’smore,weconductfullyonboardreal-
| world exploration |     | in  | various | challenging |     | environments. |     | Both |     |     |     |     |     |     |     |
| ----------------- | --- | --- | ------- | ----------- | --- | ------------- | --- | ---- | --- | --- | --- | --- | --- | --- | --- |
the simulation and real-world tests demonstrate an unprece- Fig.2. Anoverviewoftheproposedexplorationframework.
| dented | performance |     | of our | method | compared |     | to state-of-the- |     |     |     |     |     |     |     |     |
| ------ | ----------- | --- | ------ | ------ | -------- | --- | ---------------- | --- | --- | --- | --- | --- | --- | --- | --- |
schemeinspiredbyRRT*.Toachievefasterflight,[5]samples
| art ones.    | To benefit |               | the community, |     | we         | will make | the        | source   |             |             |        |     |            |          |     |
| ------------ | ---------- | ------------- | -------------- | --- | ---------- | --------- | ---------- | -------- | ----------- | ----------- | ------ | --- | ---------- | -------- | --- |
|              |            |               |                |     |            |           |            | safe and | dynamically | feasible    | motion |     | primitives | directly | and |
| code public. | The        | contributions |                | of  | this paper | are       | summarized |          |             |             |        |     |            |          |     |
|              |            |               |                |     |            |           |            | execute  | the most    | informative | one.   |     |            |          |     |
as follows:
1) An incrementally updated FIS, which captures essential There are also methods combining the advantages of
|                 |     |            |            |     |       |                 |     | frontier-based | and    | sampling-based |     | approaches. |             | [4,      | 18] plan |
| --------------- | --- | ---------- | ---------- | --- | ----- | --------------- | --- | -------------- | ------ | -------------- | --- | ----------- | ----------- | -------- | -------- |
| information     | of  | the entire | explored   |     | space | and facilitates |     | explo-         |        |                |     |             |             |          |          |
|                 |     |            |            |     |       |                 |     | global paths   | toward | frontiers      | and | sample      | paths       | locally. | [18]     |
| ration planning |     | in high    | frequency. |     |       |                 |     |                |        |                |     |             |             |          |          |
|                 |     |            |            |     |       |                 |     | also presented | a      | gradient-based |     | method      | to optimize |          | the lo-  |
2)Ahierarchicalplanningmethod,whichgeneratesefficient
|                 |     |        |     |          |       |       |           | cal path. | [3] samples | viewpoints |     | around | frontiers | and | finds |
| --------------- | --- | ------ | --- | -------- | ----- | ----- | --------- | --------- | ----------- | ---------- | --- | ------ | --------- | --- | ----- |
| global coverage |     | paths, | and | safe and | agile | local | maneuvers | for       |             |            |     |        |           |     |       |
high-speed exploration. the global shortest tour passing through them. [6] generates
|     |     |     |     |     |     |     |     | inspection | paths | that cover | the | frontier | completely |     | using a |
| --- | --- | --- | --- | --- | --- | --- | --- | ---------- | ----- | ---------- | --- | -------- | ---------- | --- | ------- |
3)Extensivesimulationandreal-wordteststhatvalidatethe
|     |     |     |     |     |     |     |     | sampling-based | algorithm. |     |     |     |     |     |     |
| --- | --- | --- | --- | --- | --- | --- | --- | -------------- | ---------- | --- | --- | --- | --- | --- | --- |
proposedmethod.Thesourcecodeofoursystemwillbemade
public. Most of existing methods make decision greedily and does
|     |     |     |                 |     |     |     |     | not account | for the | dynamics  | of           | the quadrotor, |            | which | leads to |
| --- | --- | --- | --------------- | --- | --- | --- | --- | ----------- | ------- | --------- | ------------ | -------------- | ---------- | ----- | -------- |
|     |     |     | II. RELATEDWORK |     |     |     |     |             |         |           |              |                |            |       |          |
|     |     |     |                 |     |     |     |     | inefficient | global  | tours and | conservative |                | maneuvers. |       | In con-  |
A. Exploration Path Planning trast,weplantoursthatefficientlycovertheentireenvironment
|         |               |       |              |      |         |        |         | and generate | dynamically   |     | feasible | minimum-time |     | trajectories |     |
| ------- | ------------- | ----- | ------------ | ---- | ------- | ------ | ------- | ------------ | ------------- | --- | -------- | ------------ | --- | ------------ | --- |
| Robotic | exploration,  |       | which        | uses | mobile  | robots | to      | map          |               |     |          |              |     |              |     |
|         |               |       |              |      |         |        |         | to enable    | agile flight. |     |          |              |     |              |     |
| unknown | environments, |       | has          | been | studied | for    | years.  | Some         |               |     |          |              |     |              |     |
| of the  | works         | focus | on exploring |      | the     | space  | quickly | [1, 5],      |               |     |          |              |     |              |     |
as this paper does. Meanwhile, other methods place more B. Quadrotor Trajectory Planning
emphasisonaccuratereconstruction[2,6].Amongthevarious
proposed methods, the frontier-based approaches are one type Trajectory planning for quadrotor has been widely studied,
|            |             |     |     |         |     |       |            | which can | be categorized |     | into | the hard-constrained |     |     | and soft- |
| ---------- | ----------- | --- | --- | ------- | --- | ----- | ---------- | --------- | -------------- | --- | ---- | -------------------- | --- | --- | --------- |
| of classic | approaches. |     | The | methods | are | first | introduced | in        |                |     |      |                      |     |     |           |
[7] and evaluated more comprehensively afterwards in [8]. To constrained approaches in major. The former is pioneered by
detectfrontiersin3Dspace,astochasticdifferentialequation- minimum-snap trajectory [19], whose closed-form solution
based method is proposed in [9]. In the original method [7], was presented [20] later. Based on [19], [21]–[23] extract
the closest frontier is selected as the next target. [1] presented convex safe regions for safe trajectory generation. To obtain a
|             |         |     |          |           |     |            |              | more reasonable | time | allocation, |     | fast | marching | [22], | kinody- |
| ----------- | ------- | --- | -------- | --------- | --- | ---------- | ------------ | --------------- | ---- | ----------- | --- | ---- | -------- | ----- | ------- |
| a different | scheme. |     | In every | decision, |     | it selects | the frontier |                 |      |             |     |      |          |       |         |
withintheFOVthatminimizesthevelocitychangetomaintain namic search [23] and mixed integer-based methods [24] are
a consistently high flight speed. This scheme is shown to proposed.[22]alsointroduced anefficientBe´ziercurve-based
|            |     |         |        |      |     |         |                | method | to guarantee | feasibility. |     |     |     |     |     |
| ---------- | --- | ------- | ------ | ---- | --- | ------- | -------------- | ------ | ------------ | ------------ | --- | --- | --- | --- | --- |
| outperform | the | classic | method | [7]. | In  | [10], a | differentiable |        |              |              |     |     |     |     |     |
measure of information gain based on frontiers is introduced, Soft-constrained methods typically formulate a non-linear
|          |       |       |           |      |          |              |     | optimization | trading | off | several | objectives. |     | Recently | [25]– |
| -------- | ----- | ----- | --------- | ---- | -------- | ------------ | --- | ------------ | ------- | --- | ------- | ----------- | --- | -------- | ----- |
| allowing | paths | to be | optimized | with | gradient | information. |     |              |         |     |         |             |     |          |       |
Sampling-based exploration, as another type of major ap- [30] applied them to local replanning, demonstrating their
proaches, generate viewpoints randomly to explore the space. attractiveperformance.Themethodswererevivedby[31]and
These methods are closely related to the concept of next best extended to continuous-time trajectories [25] later. To relieve
view (NBV) [11], which computes covering views repeatedly the issue of local minima, [26] initializes the optimization
to obtain a complete model of a scene. [12] first used NBV withcollision-freepaths.[27]introducesuniformB-splinesfor
in 3D exploration, in which it expands RRTs with accessible replanning.Morerecently,[28]furtherexploitedB-splinesand
spaceandexecutestheedgewiththehighestinformationgain demonstrated fast flight in field tests. [28] is further improved
in a receding horizon fashion. The method was extended to with topological guiding paths and perception-awareness in
| consider | uncertainty |     | of localization |     | [13], | visual | importance | [29, 30]. |     |     |     |     |     |     |     |
| -------- | ----------- | --- | --------------- | --- | ----- | ------ | ---------- | --------- | --- | --- | --- | --- | --- | --- | --- |
of different objects [14] and inspection tasks [15] later. To In this paper, we base our trajectory planning on [28] but
avoid discarding the expanded trees directly, roadmaps are extend it to optimize all parameters of B-splines. In this way,
constructedin[16,17]toreusepreviousknowledge.[2]main- thetotaltrajectorytimecanbeminimizedsothattheunknown
tains and refines a single tree continuously using a rewiring space is explored with a higher navigation speed.

ZHOUetal.:FUEL:FASTUAVEXPLORATION 3
Fig. 4. Generating candidate viewpoints for a frontier cluster. Within the
cylindricalcoordinatesystemcenteredattheaveragepositionofthecluster,
pointsaresampleduniformly.
TABLEI
DATACONTAINEDBYAFISFIiOFCLUSTERFi.
Fig. 3. Incremental frontier detection and clustering. Top: detecting and Data Explanation
removingoutdatedfrontiers.Bottom:newfrontierisdetected(left)andPCA Ci Frontiercellsthatbelongtothecluster
isperformed,thelargeclusterissplitintotwosmallerones(right). pavg,i AveragepositionofCi
Bi Axis-alignedboundingboxofCi
III. SYSTEMOVERVIEW VPi Viewpointscoveringthecluster
The proposed framework operates upon a voxel grid map.
Lcost,i Doublylinkedlistofconnectioncoststoallotherclusters
AsillustratedinFig.2,itiscomposedofanincrementalupdate
of the FIS (Sect.IV) and a hierarchical exploration planning B. Incremental Frontier Detection and Clustering
approach(Sect.V).Wheneverthemapisupdatedusingsensor
As depicted in Fig.3, every time the map is updated by
measurements,itisexaminedwhetheranyfrontierclustersare
sensor measurements, the AABB of the updated region B
influenced.Ifso,FISsofinfluencedclustersareremovedwhile m
is also recorded, within which outdated frontier clusters are
new frontiers along with their FISs are extracted (Sect.IV).
removed and new ones are searched. It starts with going
After that, the exploration planning is triggered, which finds
through all clusters and returning only those whose AABBs
globalexplorationtour,refineslocalviewpoints,andgenerates
(B )intersectwithB .Then,precisechecksareconductedfor
trajectory to a selected viewpoint successively (Sect.V). The i m
the returned clusters, among which the ones containing cells
exploration is considered finished if no frontier exists.
that are no longer frontier are removed. These two processes
are inspired by the broad/narrow phase collision detection
IV. INCREMENTALFRONTIERINFORMATIONSTRUCTURE
algorithms [32], which eliminate most unaffected clusters in
As presented in classic frontier-based exploration [7], fron-
a fast way and significantly reduce the number of expensive
tiers are defined as known-free voxels right adjacent to
precise checks.
unknown voxels, which are grouped into clusters to guide
After the removal, new frontiers are searched and clustered
the navigation. Traditionally, the extracted information is too
into groups by the region growing algorithm, similar to the
coarse to do fine-grained decision making. Besides, frontiers
classic frontier-based method. Among the groups, the ones
are retrieved by processing the entire map, which is not
withasmallnumberofcellstypicallyresultingfromnoisysen-
scalableforlargescenesandhighplanningfrequencies.Inthis
sor observations are ignored. The remaining groups, however,
work, we extract richer information from frontiers to enable
may contain large-size clusters which are not conducive to
moreelaborateplanning,anddevelopanincrementalapproach
distinguishing distinctive unknown regions and making elab-
to detect frontiers within the locally updated map.
orate decisions. Therefore, we perform Principal Component
Analysis (PCA) for each cluster and split it into two uniform
A. Frontier Information Structure
ones along the first principal axis, if the largest eigenvalue
A frontier information structure FI i is computed when exceeds a threshold. The split is conducted recursively so that
a new frontier cluster F i is created. It stores all cells C i all large clusters are divided into small ones.
belonging to the cluster and the average position p of
avg,i
C . The axis-aligned bounding box (AABB) B of the cluster
i i
C. Viewpoint Generation and Cost Update
is also computed, in order to accelerate the detection of
frontierchanges(Sect.IV-B).Toservetheexplorationplanning Intuitively, a frontier cluster implies a potential destination
(Sect.V), candidate viewpoints VP are generated around the to explore the space. However, unlike previous approaches
i
cluster.Besides,adoublylinkedlistL containingconnec- which simply navigate to the center of a cluster, we desire
cost,i
tion costs between F and all other clusters is computed. Data more elaborate decision making. To this end, when a cluster
i
stored by a FIS is listed in Tab.I. F is created, we generate a rich set of viewpoints VP =
i i

4 IEEEROBOTICSANDAUTOMATIONLETTERS.PREPRINTVERSION.ACCEPTEDDECEMBER,2020
{x ,x ,··· ,x } covering it, where x = (p ,ξ ).
i,1 i,2 i,ni i,j i,j i,j
VP are found by uniformly sampling pointsin the cylindrical
i
coordinate system whose origin locates at the cluster’s center,
as displayed in Fig.4. For each of the sampled points p lying
within the free space, the yaw angle ξ is determined as the
one maximizing sensor coverage to the cluster, by using a
yaw optimization method similar to [16]. The coverage is
evaluated as the number of frontier cells that comply with the
sensor model and are not occluded by occupied voxels. Then,
viewpoints with coverage higher than a threshold are reserved
and sorted in descending order of coverage. We reserve at Fig.5. Generatingexplorationmotioninthreecoarse-to-finesteps:(1)the
shortesttourcoveringfrontierclustersintheentireenvironmentisfound.(2)a
most N viewpoints in VP (n ≤N ) to make the local
view i i view localsegmentoftheglobaltourisrefined.(3)asafeminimum-timetrajectory
viewpoint refinement (Sect.V) tractable. isgeneratedtothefirstviewpointontherefinedtour.
To perform global planning of exploration tour (Sect.V), a
current viewpoint and passing viewpoints at all clusters. We
connection cost between each pair of clusters (F ,F ) is
k1 k2
reducethisvarianttoastandardAsymmetricTSP(ATSP)that
required. Let t (x ,x ) denotes a time lower bound
lb k1,j1 k2,j2 can be solved quickly by available algorithms, by properly
when moving between two viewpoints x and x , it is
k1,j1 k2,j2 designing the engaged cost matrix M .
computed by: tsp
Assume there are N clusters totally, M corresponds to
(cid:26) cls tsp
t (x ,x )=max length(P (p k1,j1 ,p k2,j2 )) , (1) a N cls +1 dimensions square matrix. The major part is the
lb k1,j1 k2,j1 v max N cls ×N cls block composed of the connection cost between
(cid:27)
min(|ξ −ξ |,2π−|ξ −ξ |) each pair of frontier clusters, which is computed as:
k1,j1 k2,j2 k1,j1 k2,j2
ξ˙
max M (k ,k )=M (k ,k ) (2)
tsp 1 2 tsp 2 1
where P (p ,p ) denote a collision-free path between
p and p
k1,j1
f
k
o
2
u
,j
n
2
d by a path searching algorithm, v
=t lb (x k1,1 ,x k2,1 ), k 1 ,k 2 ∈{1,2,··· ,N cls }
an
k
d
1,j ξ˙1
aret
k
h
2
e
,j
l
2
imitsofvelocityandangularrateofyaw.F
m
o
ax
r As mentioned in Sect.IV-C, this information is maintained
max
each pair (F k1 ,F k2 ), we select the viewpoints with highest when frontiers are detected. Thus, the N cls ×N cls block can
coverage and estimate the cost as t (x ,x ), in which be filled without extra overhead.
lb k1,1 k2,1
P (p ,p ) is searched on the voxel grid map using the The first row and column of M are associated with the
k1,1 k2,1 tsp
A* algorithm. current viewpoint x 0 = (p 0 ,ξ 0 ) and N cls clusters. Starting
Note that computing connection costs between all pairs from x 0 , the cost to the k-th cluster is evaluated by:
of N clusters from scratch requires O(N2 ) A* search-
cls cls M (0,k)=t (x ,x )+w ·c (x ), (3)
ing, which is considerably expensive. Fortunately, the costs tsp lb 0 k,1 c c k,1
can also be computed in an incremental manner. When any k ∈{1,2,··· ,N cls }
outdated clusters are removed (Sect.IV-B), associated cost
here a motion consistency cost c (x ) is introduced, which
items in L of all remaining FISs are erased. After that, c k,1
cost,i is generally computed as:
connectioncostsfromeachnewclustertoallotherclustersare
computedandinsertedintoL cost,i .Supposetherearek new new c (x )=cos−1 (p k,j −p 0 )·v 0 (4)
clusters in each frontier detection, the above update scheme c k,j (cid:107)p −p (cid:107)(cid:107)v (cid:107)
k,j 0 0
takes O(k ·N ) time. Practically, k is small and can be
new cls new where v is the current velocity. In some cases, multiple
regarded as a constant factor, resulting in a linear time update 0
tours have comparable time lower bound, so back-and-forth
of connection costs.
maneuvers may be generated in successive planning steps and
slow down the progress. We eliminate this inconsistency with
V. HIERARCHICALEXPLORATIONPLANNING
c (x ), which penalizes large changes in flight direction.
c k,1
Instead of adopting greedy exploration strategies or gen- OurproblemisdifferentfromstandardTSPwhosesolution
erating conservative maneuvers, we produce global paths to is a closed-loop tour. However, we can reduce it to an ATSP
cover the frontiers efficiently and plan safe and agile motions by assigning zero connection costs from other clusters to the
for faster flight. Our planner takes inspiration from the recent current viewpoint:
hierarchical quadrotor planning paradigm [21, 22, 28], and
makes decisions in three phases, as shown in Fig.5. M tsp (k,0)=0, k ∈{0,1,2,··· ,N cls } (5)
Inthisway,goingbacktothecurrentviewpointinanyclosed-
A. Global Exploration Tour Planning
loop tours contributes no extra cost, so each closed-loop tour
Our exploration planning begins with finding a global tour always contains an open-loop one with an identical cost. As
to cover existent frontier clusters efficiently. Inspired by [3], a result, we can obtain the optimal open-loop tour by finding
weformulateitasavariantoftheTravelingSalesmanProblem theoptimalclosed-looponeandretrievingitsequal-costopen-
(TSP), which computes an open-loop tour starting from the loop tour.

ZHOUetal.:FUEL:FASTUAVEXPLORATION 5
and boundary state constraints. It can be formulated as an
following optimization problem:
argmin f +wT +λ f +λ (f +f )+λ f (7)
s t c c d v a bs bs
Xc,b,∆tb
Similar to [28], f is the elastic band smoothness cost:
s
N (cid:88)b−2
f = sTR s , s =x −2x +x (8)
s i s i i c,i+2 c,i+1 c,i
i=0
Fig.6. Refiningviewpointslocallyusingthegraphsearchapproach.Along
in which R is the penalty matrix:
a truncated segment of the global tour, multiple viewpoints of each visited s
clusterareconsideredtoselecttheoptimalsetofviewpoints.
(cid:20) (cid:21)
w I 0
B. Local Viewpoint Refinement R s = s 0 ,p T 3 w (9)
s,ξ
Theglobaltourplanningfindsapromisingordertovisitall
T isthetotaltrajectorytimedependingon∆t andthenumber
clusters. Nonetheless, it involves only a single viewpoint of b
of B-spline segments:
each cluster, which are not necessarily the best combination
among all viewpoints.
T =(N +1−p )·∆t (10)
To this end, a richer set of viewpoints on a truncated seg- b b b
ment of the global tour are considered to further improve the
f , f and f are the penalties to ensure safety and dynamic
c v a
explorationrate,byusingagraphsearchapproach,asdepicted
feasibility. Given the following function:
in Fig.6. We found consecutive clusters whose viewpoints on
the global tour are closer than R rf to the current position. P(τ ,τ )= (cid:26) (τ 1 −τ 2 )2 τ 1 ≤τ 2 (11)
To simplify the notation, suppose that F i ,1 ≤ i ≤ N rf 1 2 0 else
are the considered clusters. We create graph nodes for their
viewpointsVP i andthecurrentviewpointx 0 .Theneachnode f c is evaluated as:
is connected to other nodes associated with the next cluster
with a directed edge, which compose a directed acyclic graph (cid:88)
Nb
f = P(d(p ),d ) (12)
c c,i min
capturing possible variation of the truncated tour. We utilize
i=0
the Dijkstra algorithm to search for the optimal local tour
(cid:110) (cid:111)
Ξ= x 1,j1 ,x 2,j2 ,··· ,x Nrf,jNrf that minimizes the cost: w
ob
h
s
e
t
r
a
e
cle
d
,
(p
w
c
h
,i
i
)
ch
is
ca
t
n
he
be
dis
o
t
b
a
t
n
a
c
in
e
ed
of
fr
p
o
o
m
int
th
p
e
c
E
,i
uc
to
lid
t
e
h
a
e
n
n
s
e
ig
ar
n
e
e
s
d
t
c (Ξ)=t (x ,x )+w ·c (x ) (6) distance field (ESDF) maintained by the mapping module.
rf lb 0 1,j1 c c 1,j1
Practically a clearance larger than our quadrotor’s radius
N (cid:88)rf−1
+t lb (x Nrf,jNrf ,x Nrf+1,1 )+ t lb (x k,jk ,x k+1,jk+1 ) (
f
typ
a
i
n
c
d
al
f
ly
p
d
e
m
n
in
ali
≥
ze
0
in
.5 fea
m
s
)
ib
e
le
ns
v
u
e
r
l
e
o
s
ci
s
t
a
y
fe
a
t
n
y
d
i
a
n
cc
c
e
o
l
m
er
p
a
l
t
e
io
x
n:
scenes.
k=1 v a
which also consists of time lower bounds and motion con-  
sistency. Note that it is straight forward to incorporate infor- f = N (cid:88)b−1 (cid:88) P(v ,|p˙ |)+P(ξ˙ ,|ξ˙ |) 
v max c,i,µ max c,i
mation gain [4, 12] to Equ.6, however, evaluating information  
i=0 µ∈{x,y,z}
gainfornumerousviewpointsisexpensive.Practically,wefind (13)
that simply adopting viewpoints based on their coverages is  
much faster and leads to consistently satisfactory results. f = N (cid:88)b−2 (cid:88) P(a ,|p¨ |)+P(ξ¨ ,|ξ¨ |) 
a max c,i,µ max c,i
 
i=0 µ∈{x,y,z}
C. Minimum-time B-spline Trajectory (14)
in which the control points of derivatives are utilized:
Given the discrete viewpoints, continuous trajectories are
requiredforsmoothnavigation.Ourquadrotortrajectoryplan- (cid:104) (cid:105)T x −x
x˙ = p˙ ,p˙ ,p˙ ,ξ˙ = c,i+1 c,i (15)
ning is based on a method [28] that generates smooth, safe c,i c,i,x c,i,y c,i,z c,i ∆t
b
anddynamicallyfeasibleB-splinetrajectories.Wegoonestep (cid:104) (cid:105)T x −2x +x
x¨ = p¨ ,p¨ ,p¨ ,ξ¨ = c,i+2 c,i+1 c,i
furthertooptimizeallparametersofB-splines,sothatthetotal c,i c,i,x c,i,y c,i,z c,i ∆t2
b
trajectory time is minimized to enable the quadrotor to fully (16)
utilize its dynamic capability.
As the quadrotor dynamics are differentially flat [19], we In Equ.12, 13 and 14, the convex hull property of B-spline
plantrajectoriesfortheflatoutputsx∈(x,y,z,ξ).LetX = is utilized to ensure the feasibility efficiently. For brevity we
cb
{x ,x ,··· ,x } where x =(p ,ξ ) be the N +1 refer the reader to [28] for more details.
c,0 c,1 c,Nb c,i c,i c,i b
controlpointsofap degreeuniformB-spline,and∆t bethe Lastly,wesetthe0thto2ndorderderivativesatthestartto
b b
knotspan.WefindtheB-splinethattrades-offsmoothnessand the instantaneous state (x ,x˙ ,x¨ ) for smooth motion. The
0 0 0
total trajectory time, and satisfies safety, dynamic feasibility 0-th order derivative at the end is also determined by the

6 IEEEROBOTICSANDAUTOMATIONLETTERS.PREPRINTVERSION.ACCEPTEDDECEMBER,2020
Fig. 7. Benchmark comparison of the proposed method, classic frontier
method[7],rapidfrontiermethod[1]andNBVP[12]ina3Dspacecontaining
abridge.Theoverallexplorationpathsareshownasblue,red,greenandpink
respectively.
TABLEII
EXPLORATIONSTATISTICINTHEBRIDGEANDLARGEMAZESCENARIOS.
Scene Method Explorationtime(s) Flightdistance(m)
Avg Std Max Min Avg Std Max Min
Classic[7] 575 53 643 511 250 42 285 190 Fig. 8. The exploration progress of four methods in the bridge (top) and
Rapid[1] 288 15 305 264 286 13 303 269 largemaze(bottom)scenarios.
Bridge
NBVP[12] 857 117 1018 740 322 47 377 261
Proposed 104 1.5 105 102 165 3.8 170 161 TABLEIII
Classic[7] 814 104 961 721 419 63 509 373
AVERAGECOMPUTATIONTIMEOFEACHPROPOSEDCOMPONENT.
Large Rapid[1] 669 68 766 613 469 32 514 440
Maze NBVP[12] 1037 152 1253 925 1539 262 1898 1279 Scene Averagecomputationtime(ms)
Proposed 168 16 192 156 280 20 310 264 Frontier View.+Cost Global Local Traj.
Total
Sect.IV-B Sect.IV-C Sect.V-A Sect.V-B Sect.V-C
Bridge 4.69 4.86+5.16 1.12 4.10 4.23 24.17
viewpoint x to be visited. In implementation we use cubic
next Maze 5.21 6.06+10.97 3.53 4.98 5.47 36.23
B-splines, so the associated cost is:
In all field experiments, we localize the quadrotor by a
f bs = (cid:13) (cid:13) (cid:13) (cid:13) x c,0 +4x 6 c,1 +x c,2 −x 0 (cid:13) (cid:13) (cid:13) (cid:13) 2 + (cid:13) (cid:13) (cid:13) (cid:13) x˙ c,0 + 2 x˙ c,1 −x˙ 0 (cid:13) (cid:13) (cid:13) (cid:13) 2 v tr i o s l u l a e l r -i [ n 3 e 7 r ] tia f l or st t a r t a e ck e i s n ti g m c a o to n r tr [ o 3 l 6 o ]. f W th e e u ( s x e ,y a ,z g , e ξ o ) m t e r t a r j i e c ct c o o r n y - .
(17) We equipped our customized quadrotor platform with an Intel
+(cid:107)x¨ c,0 −x¨ 0 (cid:107)2+ (cid:13) (cid:13) (cid:13) (cid:13) x c,Nb−2 +4x 6 c,Nb−1 +x c,Nb −x next (cid:13) (cid:13) (cid:13) (cid:13) 2 R on ea a l n Se I n n s t e el D C e o p r t e h i C 7- a 8 m 55 er 0 a U D C 4 P 3 U 5i . . All the above modules run
B. Benchmark and Analysis
VI. RESULTS
We test our proposed framework in simulation. We bench-
A. Implementation Details mark it in a bridge scenario and a large maze scenario.
We set w = 1.5 in Equ.3 and 6. In global tour planning, Three methods are compared: the NBVP [12], the classic
c
the ATSP is solved using a Lin-Kernighan-Helsgaun heuristic frontier method [7] and the rapid frontier method [1]. Note
solver [33]. In local viewpoint refinement, we reserve at most that no open source code is available for [1], so we use
N =15viewpointsineachFISandtruncatetheglobaltour our implementation. In all tests the dynamic limits are set
view
within radius R rf = 5.0. For trajectory optimization, we use as v max = 2.0 m/s and ξ m ˙ ax = 0.9 rad/s for all methods.
w = 5.0, w = 2.5, w = 1.0, λ = λ = 10.0, λ = 2.0 The FOVs of the sensors are set as [80 × 60] deg with a
s,p s,ξ t c bs d
and d = 0.4 and solve the problem with a general non- maximumrangeof4.5m.Inbothscenarioseachmethodisrun
min
linear optimization solver NLopt2. Cubic B-spline (p =3) is for 3 times with the same initial configuration. Statistics and
b
used as the trajectory representation. explorationprogressesofthefourmethodsareshowninTab.II
Toachievefastexploration,anefficientmappingframework and 8 respectively. The computation time of each component
is essential. In our work, we utilize a volumetric map [34], of our method is listed in Tab.III.
whichhasbeensuccessfullyappliedtofastautonomousflights 1) Bridge Scenario: Firstly, we compare the four methods
[28, 30] in complex scenes. Similar to [35], which is widely in a 10×20×5 m3 space containing a bridge, as shown in
applied in exploration, [34] builds an occupancy grid repre- Fig.7.Theresultindicatesthatweachievemuchshorterexplo-
sentation of the space. Meanwhile it also maintains an ESDF ration time and smaller time variance. The overall exploration
incrementally to facilitate the trajectory planning. For brevity path of our method is significantly shorter, primarily because
we refer interested readers to [34] for more details about our we plan tours globally. The executed path is smoother, since
mapping framework. we refine motions locally and generate smooth trajectories.
Also, we are able to navigate at a higher flight speed, owing
2https://nlopt.readthedocs.io/en/latest/ to the minimum-time trajectory planning.

ZHOUetal.:FUEL:FASTUAVEXPLORATION 7
Fig.9. Pathgeneratedbytheproposedmethod(blue),classicfrontiermethod
[7](red),rapidfrontiermethod[1](green)andNBVP[12](pink).
Fig.11. Explorationexperimentconductedinaforest.
ments. In all tests we set the dynamics limits as v = 1.5
max
m/s, a = 0.8 m/s and ξ˙ = 0.9 rad/s. Note that we do
max max
not use any external device for localization and only rely on
the onboard state estimator.
First,wepresentfastexplorationtestsintwoindoorscenes.
The first scene is shown in Fig.1, within which we deploy
dozens of obstacles and the quadrotor should perform 3D
maneuvers to map the unknown space and avoid obstacles
simultaneously. We bound the space to be explored with a
10×6×2 m3 box. One sample map and the flight trajectory
is presented in Fig.1. The second indoor scene is a larger
environment including two rooms, where one room is similar
toscene1andtheotherisapartofanofficecontainingtables
Fig. 10. Experiments in an indoor scene composed of two room: a small and chairs. The space is bounded by a 15×11×2 m3 box.
one with tables and chairs (top left), a large room cluttered with obstacles
The quadrotor starts by exploring the large room, after which
(topright).
it proceeds to the small one. The second scene, the online
2) Large Maze Scenario: We also compare the methods
generated map and trajectory are shown in Fig.10. Note that
quantitativelyinalargemazeenvironmentshowninFig.9.The
in the two scenes the quadrotor starts out at a spot with low
exploredspaceis20×80×3m3 large.Inthisscenario,allthe
visibility, so it only maps a small region of the environment
benchmarkedmethodstakealongtimetoreachfullcoverage,
at the beginning. Finally, to validate our method in natural
due to the complexity of the scene. In contrast, our method
environments, we conduct exploration tests in a forest. The
completes the exploration 4+ times faster on average. Path
size of the area to explore is 11×10×2 m3. The experiment
executed by the four methods after completion are displayed
environment and the associated results are displayed Fig.11.
in Fig.9. Noticeably, our method explores the maze in a more
The above experiments demonstrate the capability of our
sensibleorder,withoutrevisitingthesameplacefrequently.In
method in complex real-world scenarios. They also show the
consequence,itproducesamuchshortercoveragepathandan
merits of our autonomous quadrotor system, among which
approximately linear exploration rate (Fig.8). This behavior is
the state estimation [36] and mapping modules [34] are also
owing to the global plan, without which known regions may
crucial to fullfil the real-world tasks. Video demonstration of
be revisited many times and slow down the progress, as the
all experiments is available (Fig.1), we refer the readers to it
benchmarkedmethodsdo.Alsonotethatthecomputationtime
for more details.
in the large maze is longer, mostly due to the larger scene,
which naturally involves a greater number of frontier clusters.
VII. CONCLUSIONS
In this paper, we propose a hierarchical framework for
C. Field Exploration Tests
rapid autonomous quadrotor exploration. An incrementally
To further validate the proposed method, we conduct ex- maintained FIS is introduced to provide the exploration plan-
tensive field experiments in both indoor and outdoor environ- ning with essential information. Based on FIS, a hierarchical

8 IEEEROBOTICSANDAUTOMATIONLETTERS.PREPRINTVERSION.ACCEPTEDDECEMBER,2020
planner plans exploration motions in three sequential steps, [15] A.Bircher,M.Kamel,K.Alexis,H.Oleynikova,andR.Siegwart,“Re-
whichfindsefficientglobaltours,selectsalocalsetofoptimal cedinghorizonpathplanningfor3dexplorationandsurfaceinspection,”
Auton.Robots,vol.42,no.2,pp.291–306,2018.
viewpoints, and generates minimum-time local trajectories.
[16] C. Witting, M. Fehr, R. Ba¨hnemann, H. Oleynikova, and R. Siegwart,
The method makes decisions at high frequency to respond “History-awareautonomousexplorationinconfinedenvironmentsusing
quickly to environmental changes. Both benchmark and real- mavs,”in2018IEEE/RSJInternationalConferenceonIntelligentRobots
andSystems(IROS). IEEE,2018,pp.1–9.
world tests show the competence of our method.
[17] C.Wang,D.Zhu,T.Li,M.Q.-H.Meng,andC.W.deSilva,“Efficient
One limitation of our method is assuming perfect state autonomous robotic exploration with semantic road map in indoor
estimation, as most methods do. We evaluate our method in environments,” IEEE Robotics and Automation Letters, vol. 4, no. 3,
pp.2989–2996,2019.
simulation with ground truth localization, while drifts in pose
[18] B. Charrow, G. Kahn, S. Patil, S. Liu, K. Goldberg, P. Abbeel,
are not considered. However, error in state estimation exists N. Michael, and V. Kumar, “Information-theoretic planning with tra-
generally and can not be ignored. In the future we plan to jectory optimization for dense 3d mapping.” in Proc. of Robot.: Sci.
andSyst.(RSS),vol.11,2015.
consider the state estimation uncertainty in our method and
[19] D.MellingerandV.Kumar,“Minimumsnaptrajectorygenerationand
evaluate its performance under pose drifts. controlforquadrotors,”inProc.oftheIEEEIntl.Conf.onRobot.and
Autom.(ICRA),Shanghai,China,May2011,pp.2520–2525.
[20] C. Richter, A. Bry, and N. Roy, “Polynomial trajectory planning for
aggressive quadrotor flight in dense indoor environments,” in Proc. of
REFERENCES
theIntl.Sym.ofRobot.Research(ISRR),Dec.2013,pp.649–666.
[21] J. Chen, T. Liu, and S. Shen, “Online generation of collision-free
[1] T. Cieslewski, E. Kaufmann, and D. Scaramuzza, “Rapid exploration trajectoriesforquadrotorflightinunknownclutteredenvironments,”in
with multi-rotors: A frontier selection method for high speed flight,” Proc.oftheIEEEIntl.Conf.onRobot.andAutom.(ICRA),Stockholm,
inProc.oftheIEEE/RSJIntl.Conf.onIntell.RobotsandSyst.(IROS). Sweden,May2016,pp.1476–1483.
IEEE,2017,pp.2135–2142. [22] F.Gao,W.Wu,Y.Lin,andS.Shen,“Onlinesafetrajectorygeneration
[2] L.Schmid,M.Pantic,R.Khanna,L.Ott,R.Siegwart,andJ.Nieto,“An forquadrotorsusingfastmarchingmethodandbernsteinbasispolyno-
efficientsampling-basedmethodforonlineinformativepathplanningin mial,” in Proc. of the IEEE Intl. Conf. on Robot. and Autom. (ICRA),
unknownenvironments,”IEEERoboticsandAutomationLetters,vol.5, Brisbane,Australia,May2018.
no.2,pp.1500–1507,2020. [23] W.Ding, W.Gao,K.Wang, andS.Shen,“An efficientb-spline-based
[3] Z.Meng,H.Qin,Z.Chen,X.Chen,H.Sun,F.Lin,andM.H.AngJr, kinodynamicreplanningframeworkforquadrotors,”IEEETransactions
“Atwo-stageoptimizednext-viewplanningframeworkfor3-dunknown onRobotics,vol.35,no.6,pp.1287–1306,2019.
environmentexploration,andstructuralreconstruction,”IEEERobotics [24] J. Tordesillas, B. T. Lopez, and J. P. How, “FASTER: Fast and safe
andAutomationLetters,vol.2,no.3,pp.1680–1687,2017. trajectoryplannerforflightsinunknownenvironments,”inProc.ofthe
[4] M. Selin, M. Tiger, D. Duberg, F. Heintz, and P. Jensfelt, “Efficient IEEE/RSJIntl.Conf.onIntell.RobotsandSyst.(IROS). IEEE,2019.
autonomous exploration planning of large-scale 3-d environments,” [25] H.Oleynikova,M.Burri,Z.Taylor,J.Nieto,R.Siegwart,andE.Gal-
IEEE Robotics and Automation Letters, vol. 4, no. 2, pp. 1699–1706, ceran, “Continuous-time trajectory optimization for online uav replan-
2019. ning,” in Proc. of the IEEE/RSJ Intl. Conf. on Intell. Robots and
[5] M. Dharmadhikari, T. Dang, L. Solanka, J. Loje, H. Nguyen, Syst.(IROS),Daejeon,Korea,Oct.2016,pp.5332–5339.
N. Khedekar, and K. Alexis, “Motion primitives-based path planning [26] F. Gao, Y. Lin, and S. Shen, “Gradient-based online safe trajectory
forfastandagileexplorationusingaerialrobots,”inProc.oftheIEEE generation for quadrotor flight in complex environments,” in Proc. of
Intl.Conf.onRobot.andAutom.(ICRA). IEEE,2020,pp.179–185. theIEEE/RSJIntl.Conf.onIntell.RobotsandSyst.(IROS),Sept2017,
[6] S.SongandS.Jo,“Onlineinspectionpathplanningforautonomous3d pp.3681–3688.
modelingusingamicro-aerialvehicle.”inProc.oftheIEEEIntl.Conf. [27] V. Usenko, L. von Stumberg, A. Pangercic, and D. Cremers, “Real-
onRobot.andAutom.(ICRA),2017,pp.6217–6224. time trajectory replanning for mavs using uniform b-splines and a 3d
[7] B.Yamauchi,“Afrontier-basedapproachforautonomousexploration,” circular buffer,” in Proc. of the IEEE/RSJ Intl. Conf. on Intell. Robots
inProceedings1997IEEEInternationalSymposiumonComputational andSyst.(IROS). IEEE,2017,pp.215–222.
Intelligence in Robotics and Automation CIRA’97.’Towards New Com- [28] B. Zhou, F. Gao, L. Wang, C. Liu, and S. Shen, “Robust and effi-
putationalPrinciplesforRoboticsandAutomation’. IEEE,1997,pp. cientquadrotortrajectorygenerationforfastautonomousflight,”IEEE
146–151. RoboticsandAutomationLetters,vol.4,no.4,pp.3529–3536,2019.
[8] M. Julia´, A. Gil, and O. Reinoso, “A comparison of path planning [29] B.Zhou,F.Gao,J.Pan,andS.Shen,“Robustreal-timeuavreplanning
strategies for autonomous exploration and mapping of unknown envi- using guided gradient-based optimization and topological paths,” in
ronments,”Auton.Robots,vol.33,no.4,pp.427–444,2012. Proc. of the IEEE Intl. Conf. on Robot. and Autom. (ICRA). IEEE,
[9] S. Shen, N. Michael, and V. Kumar, “Stochastic differential equation- 2020,pp.1208–1214.
basedexplorationalgorithmforautonomousindoor3dexplorationwith [30] B.Zhou,J.Pan,F.Gao,andS.Shen,“Raptor:Robustandperception-
amicro-aerialvehicle,”Intl.J.Robot.Research(IJRR),vol.31,no.12, aware trajectory replanning for quadrotor fast flight,” arXiv preprint
pp.1431–1444,2012. arXiv:2007.03465,2020.
[10] D. Deng, R. Duan, J. Liu, K. Sheng, and K. Shimada, “Robotic ex- [31] N.Ratliff,M.Zucker,J.A.Bagnell,andS.Srinivasa,“Chomp:Gradient
plorationofunknown2denvironmentusingafrontier-basedautomatic- optimization techniques for efficient motion planning,” in Proc. of the
differentiableinformationgainmeasure,”in2020IEEE/ASMEInterna- IEEEIntl.Conf.onRobot.andAutom.(ICRA),May2009,pp.489–494.
tionalConferenceonAdvancedIntelligentMechatronics(AIM). IEEE, [32] C.Ericson,Real-timecollisiondetection. CRCPress,2004.
2020,pp.1497–1503. [33] K. Helsgaun, “An effective implementation of the lin–kernighan trav-
[11] C. Connolly, “The determination of next best views,” in Proc. of the eling salesman heuristic,” European Journal of Operational Research,
IEEE Intl. Conf. on Robot. and Autom. (ICRA), vol. 2. IEEE, 1985, vol.126,no.1,pp.106–130,2000.
pp.432–435. [34] L. Han, F. Gao, B. Zhou, and S. Shen, “Fiesta: Fast incremental
[12] A. Bircher, M. Kamel, K. Alexis, H. Oleynikova, and R. Siegwart, euclidean distance fields for online motion planning of aerial robots,”
“Recedinghorizon”next-best-view”plannerfor3dexploration,”inProc. arXivpreprintarXiv:1903.02144,2019.
oftheIEEEIntl.Conf.onRobot.andAutom.(ICRA). IEEE,2016,pp. [35] K.M.Wurm,A.Hornung,M.Bennewitz,C.Stachniss,andW.Burgard,
1462–1468. “Octomap:Aprobabilistic,flexible,andcompact3dmaprepresentation
[13] C.Papachristos,S.Khattak,andK.Alexis,“Uncertainty-awarereceding for robotic systems,” in Proc. of the IEEE Intl. Conf. on Robot. and
horizon exploration and mapping using aerial robots,” in 2017 IEEE Autom.(ICRA),vol.2,Anchorage,AK,US,May2010.
international conference on robotics and automation (ICRA). IEEE, [36] T.Qin,P.Li,andS.Shen,“Vins-mono:Arobustandversatilemonocular
2017,pp.4568–4575. visual-inertialstateestimator,”IEEETrans.Robot.(TRO),vol.34,no.4,
[14] T.Dang,C.Papachristos,andK.Alexis,“Visualsaliency-awarereceding pp.1004–1020,2018.
horizon autonomous exploration with application to aerial robotics,” [37] T.Lee,M.Leoky,andN.H.McClamroch,“Geometrictrackingcontrol
in 2018 IEEE International Conference on Robotics and Automation ofaquadrotoruavonse(3),”inProc.oftheIEEEControlandDecision
(ICRA). IEEE,2018,pp.2526–2533. Conf.(CDC),Atlanta,GA,Dec.2010,pp.5420–5425.