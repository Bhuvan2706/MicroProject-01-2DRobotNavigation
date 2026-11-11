import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

def plot_robot_path(trajectory, target_position, save_path=True):
    trajectory = np.array(trajectory, dtype = float)
    target_position = np.array(target_position, dtype = float)
    x_pos = trajectory[:, 0]
    y_pos = trajectory[:, 1]    
    plt.figure(figsize = (9,7))
    plt.plot(x_pos, y_pos, color = 'royalblue', linewidth =2, marker = 'o', markersize = 4, label = 'Robot Path')
    plt.scatter(x_pos[0], y_pos[0], color = 'green', s = 130, label = 'start', zorder = 5)
    plt.scatter(target_position[0], target_position[1], color = 'red', s = 160, marker = '*', label = 'Target', zorder = 5)
    plt.scatter(x_pos[-1], y_pos[-1], color = 'orange', s = 100, label = 'Final Position', zorder = 6)    
    plt.title('2D Autonomous Robot Navigation#')
    plt.xlabel('X Position')
    plt.ylabel('Y Position')
    plt.grid(True, linestyle = '--', alpha = 0.5)
    plt.legend()
    plt.axis('equal')
    plt.tight_layout()
    if save_path:
        results_dir = Path(__file__).resolve().parent.parent /'results'
        results_dir.mkdir(parents=True, exist_ok=True)
        save_path = results_dir / 'robot_navigation_path.png'
        plt.savefig(save_path, dpi = 300)
        print(f'\n Graph saved to {save_path}')

    plt.show()
    plt.close()