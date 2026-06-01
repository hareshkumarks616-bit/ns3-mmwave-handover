import socket
import torch
import torch.nn as nn
import torch.optim as optim
import random
import csv
import os
from collections import deque

UDP_IP = "127.0.0.1"
UDP_PORT = 9999

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

class VnfDQN(nn.Module):
    def __init__(self):
        super(VnfDQN, self).__init__()
        self.fc1 = nn.Linear(6, 24)
        self.fc2 = nn.Linear(24, 24)
        self.out = nn.Linear(24, 3)

    def forward(self, x):
        x = torch.relu(self.fc1(x))
        x = torch.relu(self.fc2(x))
        return self.out(x)

model = VnfDQN()
if os.path.exists("vnf_dqn_model.pth"):
    model.load_state_dict(torch.load("vnf_dqn_model.pth"))

optimizer = optim.Adam(model.parameters(), lr=0.005)
loss_fn = nn.MSELoss()

gamma = 0.99        
# --- CRITICAL RL FIXES FOR 300 EPISODES ---
epsilon = 1.0       # Start at 100% exploration (random guessing to learn the environment)
epsilon_decay = 0.97 # Forces epsilon down to 0.1 by episode ~80
epsilon_min = 0.1   # Always keep a 10% chance to explore new network states

memory = deque(maxlen=2000)
batch_size = 32

def calculate_reward(cpu_dl, delay_dl, vnfs):
    reward = 10.0 
    if delay_dl > 15.0: reward -= 50.0   
    if cpu_dl > 80.0: reward -= 30.0     
    reward -= (vnfs * 2.0)               
    return reward

episode_reward = 0.0
episode_count = 1
steps_this_episode = 0

print(f"RL Agent listening on {UDP_IP}:{UDP_PORT}...")
print("Training initialized for 100 episodes...")

try:
    with open('training_rewards.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['Episode', 'Total_Reward', 'Epsilon'])

        while True:
            data, addr = sock.recvfrom(1024)
            state_str = data.decode('utf-8')
            state_vals = [float(x) for x in state_str.split(',')]
            state_tensor = torch.tensor(state_vals, dtype=torch.float32)

            cpu_dl, cpu_ul, delay_dl, delay_ul, tp, vnfs = state_vals

            # Epsilon-Greedy Action Selection
            if random.random() < epsilon:
                action = random.randint(0, 2) # Explore: random action
            else:
                with torch.no_grad():
                    q_values = model(state_tensor)
                    action = torch.argmax(q_values).item() # Exploit: best action

            reward = calculate_reward(cpu_dl, delay_dl, vnfs)
            episode_reward += reward
            
            memory.append((state_tensor, action, reward))

            if len(memory) >= batch_size:
                batch = random.sample(memory, batch_size)
                optimizer.zero_grad()
                loss = 0
                for b_state, b_action, b_reward in batch:
                    q_vals = model(b_state)
                    target = q_vals.clone()
                    target[b_action] = b_reward 
                    loss += loss_fn(q_vals, target.detach())
                loss.backward()
                optimizer.step()

            sock.sendto(str(action).encode('utf-8'), addr)

            steps_this_episode += 1
            
            # Assuming 5 steps per ns-3 simulation run (t=1, 2, 3, 4, 5)
            if steps_this_episode >= 5: 
                if epsilon > epsilon_min:
                    epsilon *= epsilon_decay
                    
                print(f"--- Episode {episode_count} Finished | Total Reward: {episode_reward:.1f} | Epsilon: {epsilon:.3f} ---")
                writer.writerow([episode_count, episode_reward, epsilon])
                f.flush()
                
                # Save the model periodically so you don't lose progress
                if episode_count % 10 == 0:
                    torch.save(model.state_dict(), "vnf_dqn_model.pth")
                
                episode_count += 1
                episode_reward = 0.0
                steps_this_episode = 0

except KeyboardInterrupt:
    print("\nStopping RL Agent...")
    torch.save(model.state_dict(), "vnf_dqn_model.pth") # Save model on manual exit
    print("Model saved to vnf_dqn_model.pth")
    sock.close()
