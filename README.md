# Crawler Configuration Prediction (ROS 2)

This repository provides a geometry-based framework for configuration
prediction, traversability estimation, and path planning for
articulated crawler robots.

The details of the proposed framework will be available soon
in our forthcoming journal paper.

## Installation

Install ROS 2 Humble, then run:

```bash
mkdir -p ~/ws_crawler/src
cd ~/ws_crawler/src
git clone https://github.com/kotarokanazawa/crawler-configuration-prediction.git \
  crawler_configuration_prediction
cd crawler_configuration_prediction
./scripts/setup_ros2.sh
source ../../install/setup.bash
```
## Configuration Prediction

```bash
ros2 launch crawler_configuration_prediction terrain_polynomial.launch.py
```

![Crawler configuration prediction in RViz](pic/configurationprediction.png)

## Run the complete PCD demo

```bash
ros2 launch crawler_configuration_prediction pcd_global_planning.launch.py
```
![Global path planning in RViz](pic/pathplanning.png)
<!-- ![Global planning with the configuration costmap in RViz](pic/planningwithcostmap.png) -->


## License

BSD 3-Clause. See [LICENSE](LICENSE).

## Citation

Our journal paper has been accepted for publication
and will be available soon！

Citation information will be updated upon publication.

## Presentation Video
https://youtu.be/ENOmpySWnIA
