#include "task_assigner.hpp"
#include "planner_constants.hpp"

TaskAssigner::TaskAssigner(int num_robots)
{
    this->num_robots = num_robots;
}

TaskAssigner::~TaskAssigner()
{
}

std::vector<int> TaskAssigner::assign_pallets_to_robots_simple(
    std::vector<std::vector<double>> robot_poses,
    std::vector<std::vector<double>> pallet_and_goal_poses)
{
    std::vector<int> task_assignments;
    int n_robots = (int)robot_poses.size();

    std::cout << "[TaskAssigner] Danh sach pallet da hoan thanh: ";
    for (int i = 0; i < (int)this->dropped_off_pallets.size(); i++)
    {
        std::cout << this->dropped_off_pallets[i] << " ";
    }
    std::cout << std::endl;

    std::vector<int> currently_assigned;

    for (int i = 0; i < n_robots; i++)
    {
        bool task_assigned = false;
        for (int j = 0; j < (int)pallet_and_goal_poses.size(); j++)
        {

            bool already_done = std::find(this->dropped_off_pallets.begin(),
                                          this->dropped_off_pallets.end(), j)
                                != this->dropped_off_pallets.end();

            bool already_assigned = std::find(currently_assigned.begin(),
                                              currently_assigned.end(), j)
                                   != currently_assigned.end();

            if (!already_done && !already_assigned)
            {
                task_assignments.push_back(j);
                currently_assigned.push_back(j);
                task_assigned = true;
                break;
            }
        }
        if (!task_assigned)
        {
            task_assignments.push_back(-1);
        }
    }

    return task_assignments;
}

std::vector<int> TaskAssigner::assign_pallets_to_robots_heuristic(
    std::vector<std::vector<double>> robot_poses,
    std::vector<std::vector<double>> pallet_and_goal_poses)
{
    int n_robots = (int)robot_poses.size();
    int n_tasks = (int)pallet_and_goal_poses.size();
    std::vector<int> result(n_robots, -1);

    std::vector<int> available_tasks;
    for (int i = 0; i < n_tasks; i++)
    {
        if (std::find(this->dropped_off_pallets.begin(),
                      this->dropped_off_pallets.end(), i) == this->dropped_off_pallets.end())
        {
            available_tasks.push_back(i);
        }
    }
    if (n_robots == 0 || available_tasks.empty())
    {
        return result;
    }

    int m = (int)available_tasks.size();
    std::vector<std::vector<double>> dist(n_robots, std::vector<double>(m, 0.0));
    for (int r = 0; r < n_robots; r++)
    {
        for (int k = 0; k < m; k++)
        {
            int ti = available_tasks[k];
            double dx = pallet_and_goal_poses[ti][0] - robot_poses[r][0];
            double dy = pallet_and_goal_poses[ti][1] - robot_poses[r][1];
            dist[r][k] = std::sqrt(dx * dx + dy * dy);
        }
    }

    if (n_robots <= 6 && m <= 10)
    {
        int target_matches = std::min(n_robots, m);
        double best_cost = 1e18;
        std::vector<int> best_assign(n_robots, -1);
        std::vector<int> cur_assign(n_robots, -1);
        std::vector<bool> used_task(m, false);

        auto search = [&](auto &self, int r, int matched, double cost) -> void {
            if (cost >= best_cost)
                return;
            if (matched == target_matches)
            {
                best_cost = cost;
                best_assign = cur_assign;
                return;
            }
            int remaining_robots = n_robots - r;
            int needed = target_matches - matched;
            if (remaining_robots < needed)
                return;

            for (int k = 0; k < m; k++)
            {
                if (used_task[k])
                    continue;
                used_task[k] = true;
                cur_assign[r] = available_tasks[k];
                self(self, r + 1, matched + 1, cost + dist[r][k]);
                cur_assign[r] = -1;
                used_task[k] = false;
            }
            if (remaining_robots > needed)
            {
                cur_assign[r] = -1;
                self(self, r + 1, matched, cost);
            }
        };

        search(search, 0, 0, 0.0);
        return best_assign;
    }

    // Greedy fallback for large robot/task counts
    std::vector<bool> robot_assigned(n_robots, false);
    for (int k = 0; k < m; k++)
    {
        int closest_robot = -1;
        double closest_dist = 1e18;
        for (int r = 0; r < n_robots; r++)
        {
            if (!robot_assigned[r] && dist[r][k] < closest_dist)
            {
                closest_robot = r;
                closest_dist = dist[r][k];
            }
        }
        if (closest_robot != -1)
        {
            result[closest_robot] = available_tasks[k];
            robot_assigned[closest_robot] = true;
        }
    }
    return result;
}

void TaskAssigner::reset()
{
    this->dropped_off_pallets.clear();
    this->task_assignments.clear();
}

void TaskAssigner::assign_pallets_to_robots(
    std::vector<std::vector<double>> robot_poses,
    std::vector<std::vector<double>> pallet_and_goal_poses)
{
    if (USE_HEURISTIC)
    {
        this->task_assignments = this->assign_pallets_to_robots_heuristic(robot_poses, pallet_and_goal_poses);
    }
    else
    {
        this->task_assignments = this->assign_pallets_to_robots_simple(robot_poses, pallet_and_goal_poses);
    }
}

void TaskAssigner::unassign_pallet_from_robot(int robot_id)
{
    if (robot_id < 0 || robot_id >= (int)this->task_assignments.size())
        return;
    int pallet_id = this->task_assignments[robot_id];
    this->task_assignments[robot_id] = -1;

    int index = -1;
    for (int i = 0; i < (int)this->dropped_off_pallets.size(); i++)
    {
        if (this->dropped_off_pallets[i] == pallet_id)
        {
            index = i;
            break;
        }
    }

    if (index != -1)
    {
        this->dropped_off_pallets.erase(this->dropped_off_pallets.begin() + index);
    }
}

std::vector<int> TaskAssigner::get_task_assignments()
{
    return this->task_assignments;
}
