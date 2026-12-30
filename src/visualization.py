import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
from pathlib import Path

RESULTS_DIR = Path(__file__).resolve().parent.parent / 'results'
MAP_COLORS = {'Free': 'white', 'Explored': '#cce3fd', 'Obstacle': '#444444'}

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
    plt.title('2D Autonomous Robot Navigation')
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


def _draw_map(ax, grid, expanded, start, goal):
    cells = grid.get_grid() * 2
    for x, y in expanded:
        cells[y, x] = 1

    ax.imshow(
        cells, origin='lower', vmin=0, vmax=2,
        cmap=ListedColormap(list(MAP_COLORS.values()))
    )
    ax.set_xticks(np.arange(-0.5, grid.width), minor=True)
    ax.set_yticks(np.arange(-0.5, grid.height), minor=True)
    ax.grid(which='minor', color='#e7e7e7', linewidth=0.5)
    ax.tick_params(which='minor', length=0)
    ax.scatter(*start, color='green', s=110, label='Start', zorder=5)
    ax.scatter(*goal, color='red', s=170, marker='*', label='Target', zorder=5)


def _add_legend(fig, ax):
    handles, _ = ax.get_legend_handles_labels()
    handles += [
        Patch(facecolor=MAP_COLORS[name], edgecolor='#999999', label=name)
        for name in ('Explored', 'Obstacle')
    ]
    fig.legend(handles=handles, loc='lower center', ncol=len(handles), frameon=False)


def _save_and_show(fig, filename):
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    save_path = RESULTS_DIR / filename
    fig.savefig(save_path, dpi=200)
    print(f'\nGraph saved to {save_path}')

    plt.show()
    plt.close(fig)


def plot_planned_path(grid, result, trajectory, algorithm):
    trajectory = np.array(trajectory, dtype=float)

    fig, ax = plt.subplots(figsize=(9, 7))
    _draw_map(ax, grid, result.expanded, result.path[0], result.path[-1])
    ax.plot(
        trajectory[:, 0], trajectory[:, 1], color='royalblue',
        linewidth=2, marker='o', markersize=4, label='Robot Path'
    )
    ax.set_title(f'Robot Following the {algorithm} Path')
    ax.set_xlabel('X Position')
    ax.set_ylabel('Y Position')
    _add_legend(fig, ax)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    _save_and_show(fig, 'planned_path.png')


def plot_algorithm_comparison(grid, results, start, goal):
    fig, axes = plt.subplots(2, 2, figsize=(12, 9), sharex=True, sharey=True)

    for ax, (name, result) in zip(axes.flat, results.items()):
        _draw_map(ax, grid, result.expanded, start, goal)
        if result.found:
            x_pos, y_pos = zip(*result.path)
            ax.plot(x_pos, y_pos, color='royalblue', linewidth=2.5, label='Path')
        ax.set_title(
            f'{name}: {result.path_length} moves, '
            f'{result.nodes_expanded} cells explored'
        )

    fig.supxlabel('X Position', y=0.05)
    fig.supylabel('Y Position')
    _add_legend(fig, axes[0, 0])
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    _save_and_show(fig, 'algorithm_comparison.png')
