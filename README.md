# mmWave ns-3 module (Custom Handover & ML Integration)

This is an [ns-3](https://www.nsnam.org "ns-3 Website") module for the simulation of 5G cellular networks operating at mmWaves. A description of the base module can be found in [this paper](https://ieeexplore.ieee.org/document/8344116/ "mmwave paper").

Main features:

* Support of a wide range of channel models, including the model based on 3GPP TR 38.901 for frequencies between 0.5 and 100 GHz. Ray tracing and measured traces can also be used.
* Custom PHY and MAC classes supporting the 3GPP NR frame structure and numerologies.
* Custom schedulers for supporting dynamic TDD formats.
* Carrier Aggregation at the MAC layer.
* Enhancements to the RLC layer with re-segmentation of packets for retransmissions.
* Dual Connectivity with LTE base stations, with fast secondary cell handover and channel tracking.
* Simulation of core network elements (with also the MME as a real node).

## Installation
This repository contains a clean, source-controlled installation of the `ns3-mmwave` module, explicitly tailored for custom handover implementations. To comply with version control best practices, compiled build artifacts and simulation output traces are excluded.

Use these commands to download and build this repository locally:
```bash
git clone [https://github.com/hareshkumarks616-bit/ns3-mmwave-handover.git](https://github.com/hareshkumarks616-bit/ns3-mmwave-handover.git)
cd ns3-mmwave-handover
./ns3 configure --enable-examples
./ns3 build

## Machine Learning & Reinforcement Learning Integration
This repository features an integrated PyTorch agent to evaluate Network Function Virtualization (NFV) and Service Function Chaining (SFC) via machine learning.

To use the nfv-sfc-mmwave-ml-script.cc script, you must configure a Python-based PyTorch environment to run the RL agent.

1. Enable the ML Environment
Before running the simulation, you must activate your Python virtual environment on Ubuntu. Assuming your environment is named ml-env, run:

Bash
source ml-env/bin/activate

2. Run the RL Agent
Once the environment is active, navigate to the root path of this ns-3 folder in your terminal and execute the Python agent:

Bash
python3 scratch/rl_agent.py

3. Execute the Automated Training Loop
To automate the interaction between the ns-3 C++ simulation script and the Python RL agent, use the provided shell script in the root directory:

Bash


bash train_loop.sh
Usage example (Standard mmWave)
You can use the following command to run the standard mmwave-simple-epc example:

Bash


./ns3 run mmwave-simple-epc
Other standard examples are included in src/mmwave/examples/

Documentation
The documentation of the base module is available at this link.

Related modules
MilliCar is an ns-3 module for the simulation of mmWave NR V2X networks. Check this repo for further details.

A separate module is being developed for mmWave UE Energy Consumption.

ns3-mmwave-iab is an extended version of ns3-mmWave adding wireless relaying capabilities to an ns-3 NetDevice. Check this repo for further details.

References
The following papers describe in detail the features implemented in the base mmWave module:

End-to-End Simulation of 5G mmWave Networks

Integration of Carrier Aggregation and Dual Connectivity for the ns-3 mmWave Module

Implementation of A Spatial Channel Model for ns-3

Performance Comparison of Dual Connectivity and Hard Handover for LTE-5G Tight Integration

If you use the base mmWave module in your research, please cite:
M. Mezzavilla, M. Zhang, M. Polese, R. Ford, S. Dutta, S. Rangan, M. Zorzi, "End-to-End Simulation of 5G mmWave Networks," in IEEE Communications Surveys & Tutorials, vol. 20, no. 3, pp. 2237-2263, thirdquarter 2018. bibtex available here

Original Base Module Authors
The original ns-3 mmWave module is the result of the development effort carried out by NYU Wireless and the University of Padova. The main contributors to the base framework are:

Tommaso Zugno, Michele Polese, Matteo Pagin, Mattia Lecci, Matteo Drago, Mattia Rebato, Marco Giordani (University of Padova)

Menglei Zhang, Marco Mezzavilla, Sourjya Dutta, Russell Ford (NYU Wireless)

Gabriel Arrobo (Intel)

License
This software is licensed under the terms of the GNU GPLv2, as like as ns-3. See the LICENSE file for more details.

Custom Extensions & ML Integration Author
Hareshkumar K.S. Core Software Development & Network Architecture ``
