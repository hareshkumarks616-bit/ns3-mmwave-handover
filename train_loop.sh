#!/bin/bash

# Define the number of training episodes
EPISODES=80

echo "Starting NS-3 RL Training Loop for $EPISODES episodes..."

for i in $(seq 1 $EPISODES)
do
    echo "========================================"
    echo " Running Episode $i of $EPISODES"
    echo "========================================"
    
    # Run the NS-3 simulation
    ./ns3 run scratch/nfv-sfc-mmwave-ml-script.cc > /dev/null 2>&1
    
    # Brief pause to ensure sockets clear
    sleep 1
done

echo "Training complete!"
