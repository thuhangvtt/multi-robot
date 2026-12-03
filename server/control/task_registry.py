import json
import os
from pathlib import Path


class TaskRegistry:
    def __init__(self, path, pallet_ids, goal_ids):
        self.path = Path(path) if path is not None else None
        self.pallet_ids = list(pallet_ids)
        self.goal_ids = list(goal_ids)
        if (len(set(self.pallet_ids)) != len(self.pallet_ids)
                or len(set(self.goal_ids)) != len(self.goal_ids)
                or set(self.pallet_ids) & set(self.goal_ids)):
            raise ValueError('Pallet and goal IDs must be unique and disjoint')
        self.tasks = {}
        if self.path is not None and self.path.exists():
            saved = json.loads(self.path.read_text(encoding='utf-8'))
            if saved.get('version') == 2:
                self.tasks = saved['tasks']
            else:
                self.tasks = {k: t for k, t in saved.items() if t['state'] != 'PENDING'}
        for task in self.tasks.values():
            if task['pallet_id'] not in self.pallet_ids or (
                    task['state'] != 'PENDING' and task['goal_id'] not in self.goal_ids):
                raise ValueError('Saved task IDs differ from configured marker classes')
            if task['state'] == 'PENDING':
                task['goal_id'] = None
        if any(t['state'] not in ('PENDING', 'DELIVERED') for t in self.tasks.values()):
            raise RuntimeError('Unverified previous mission: inspect payloads and reconcile task ledger before restarting')

    def save(self):
        if self.path is None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix('.tmp')
        temporary.write_text(json.dumps({'version': 2, 'pairing': 'parrot_visible_order',
                                        'tasks': self.tasks}, indent=2), encoding='utf-8')
        os.replace(temporary, self.path)

    def create_manual_order(self, pallet_id, goal_id):
        pallet_id = int(pallet_id)
        goal_id = int(goal_id)
        if pallet_id not in self.pallet_ids or goal_id not in self.goal_ids:
            raise ValueError(f'Invalid pallet ({pallet_id}) or goal ({goal_id}) ID')

        existing = self.tasks.get(str(pallet_id))
        if existing and existing['state'] in ('ASSIGNED', 'AWAITING_VERIFICATION', 'DELIVERED'):
            raise ValueError(f'Pallet {pallet_id} is already {existing["state"]}')

        for key, task in self.tasks.items():
            if key == str(pallet_id):
                continue
            if task['goal_id'] == goal_id and (
                task['state'] != 'PENDING' or task.get('manual')
            ):
                raise ValueError(f'Goal {goal_id} is already reserved by pallet {key}')

        order = dict(
            pallet_id=pallet_id,
            goal_id=goal_id,
            state='PENDING',
            robot_id=None,
            manual=True,
        )
        self.tasks[str(pallet_id)] = order
        self.save()
        return order

    def cancel_order(self, pallet_id):
        key = str(int(pallet_id))
        task = self.tasks.get(key)
        if task is None or task['state'] != 'PENDING':
            return False
        self.tasks.pop(key, None)
        self.save()
        return True

    def pending_dispatchable(self, markers, auto_mode=True):
        discovered = False
        if auto_mode:
            for fid in self.pallet_ids:
                if fid in markers and str(fid) not in self.tasks:
                    self.tasks[str(fid)] = dict(pallet_id=fid, goal_id=None, state='PENDING', robot_id=None, manual=False)
                    discovered = True

        for task in self.tasks.values():
            if task['state'] == 'PENDING' and not task.get('manual'):
                task['goal_id'] = None
        if discovered:
            self.save()

        used_goals = {
            t['goal_id']
            for t in self.tasks.values()
            if t['goal_id'] is not None and (t['state'] != 'PENDING' or t.get('manual'))
        }

        proposals = []
        # 1. Manual orders whose pallet & goal are both visible take priority
        for task in self.tasks.values():
            if (task['state'] == 'PENDING' and task.get('manual')
                    and task['pallet_id'] in markers and task['goal_id'] in markers):
                proposals.append(task)

        if auto_mode:
            auto_pallets = [
                self.tasks[str(fid)]
                for fid in self.pallet_ids
                if fid in markers
                and str(fid) in self.tasks
                and self.tasks[str(fid)]['state'] == 'PENDING'
                and not self.tasks[str(fid)].get('manual')
            ]
            free_goals = [
                fid for fid in self.goal_ids
                if fid in markers and fid not in used_goals
            ]
            for task, goal in zip(auto_pallets, free_goals):
                task['goal_id'] = goal
                proposals.append(task)

        return proposals

    def assign_single(self, task, hw_id, delivery_pose=None):
        if task['state'] != 'PENDING' or task['goal_id'] is None:
            raise ValueError('Task must be PENDING with a goal_id to assign')
        task.update(state='ASSIGNED', robot_id=int(hw_id))
        if delivery_pose is not None:
            task['delivery_pose'] = [float(delivery_pose[0]), float(delivery_pose[1]), float(delivery_pose[2])]
        self.save()
        return task

    def complete_robot_task(self, hw_id):
        hw_id = int(hw_id)
        for task in self.tasks.values():
            if task['state'] == 'ASSIGNED' and task.get('robot_id') == hw_id:
                task['state'] = 'DELIVERED'
                self.save()
                return task
        return None

    def fail_robot_task(self, hw_id):
        hw_id = int(hw_id)
        for task in self.tasks.values():
            if task['state'] == 'ASSIGNED' and task.get('robot_id') == hw_id:
                task['state'] = 'FAILED'
                task['robot_id'] = None
                self.save()
                return task
        return None

    def requeue_robot_task(self, hw_id, max_requeues=2):
        hw_id = int(hw_id)
        for task in self.tasks.values():
            if task['state'] == 'ASSIGNED' and task.get('robot_id') == hw_id:
                task['requeues'] = int(task.get('requeues', 0)) + 1
                if task['requeues'] <= max_requeues:
                    task['state'] = 'PENDING'
                    task['robot_id'] = None
                    if not task.get('manual'):
                        task['goal_id'] = None
                    self.save()
                    return task, True
                task['state'] = 'FAILED'
                task['robot_id'] = None
                self.save()
                return task, False
        return None, False

    def get_snapshot(self):
        items = []
        counts = {'pending': 0, 'assigned': 0, 'delivered': 0, 'failed': 0}
        for key in sorted(self.tasks.keys(), key=lambda x: int(x)):
            t = self.tasks[key]
            st = t['state']
            if st == 'PENDING':
                counts['pending'] += 1
            elif st in ('ASSIGNED', 'AWAITING_VERIFICATION'):
                counts['assigned'] += 1
            elif st == 'DELIVERED':
                counts['delivered'] += 1
            elif st == 'FAILED':
                counts['failed'] += 1
            items.append({
                'pallet_id': int(t['pallet_id']),
                'goal_id': int(t['goal_id']) if t.get('goal_id') is not None else None,
                'state': st,
                'robot_id': int(t['robot_id']) if t.get('robot_id') is not None else None,
                'manual': bool(t.get('manual', False)),
                'requeues': int(t.get('requeues', 0)),
            })
        return {'tasks': items, 'counts': counts}

    def pending(self, markers):
        
        discovered = False
        for fid in self.pallet_ids:
            if fid in markers and str(fid) not in self.tasks:
                self.tasks[str(fid)] = dict(pallet_id=fid, goal_id=None, state='PENDING', robot_id=None)
                discovered = True
        for task in self.tasks.values():
            if task['state'] == 'PENDING':
                task['goal_id'] = None
        if discovered:
            self.save()
        used_goals = {t['goal_id'] for t in self.tasks.values() if t['state'] != 'PENDING'}
        pallets = [self.tasks[str(fid)] for fid in self.pallet_ids
                   if fid in markers and self.tasks[str(fid)]['state'] == 'PENDING']
        goals = [fid for fid in self.goal_ids if fid in markers and fid not in used_goals]
        proposals = []
        for task, goal in zip(pallets, goals):
            task['goal_id'] = goal
            proposals.append(task)
        return proposals

    def all_delivered(self):
        return bool(self.tasks) and all(t['state'] == 'DELIVERED' for t in self.tasks.values())

    def assign(self, tasks, assignments, hw_ids):
        if len(assignments) != len(hw_ids):
            raise ValueError('Assignments must match robot IDs')
        selected = [index for index in assignments if index >= 0]
        if len(set(selected)) != len(selected) or any(index >= len(tasks) for index in selected):
            raise ValueError('Invalid or duplicate task assignment')
        for index in selected:
            task = tasks[index]
            if (self.tasks.get(str(task['pallet_id'])) is not task
                    or task['state'] != 'PENDING' or task['goal_id'] is None):
                raise ValueError('Only a pending visible pallet-goal pair can be assigned')
        active = []
        for index, hw in zip(assignments, hw_ids):
            if index >= 0:
                task = tasks[index]
                task.update(state='ASSIGNED', robot_id=hw)
                active.append(task)
        self.save()
        return active

    def awaiting_verification(self, tasks):
        for task in tasks:
            task['state'] = 'AWAITING_VERIFICATION'
        self.save()

    def confirm(self, tasks):
        for task in tasks:
            if task['state'] != 'AWAITING_VERIFICATION':
                raise ValueError('Cannot confirm an unfinished task')
            task['state'] = 'DELIVERED'
        self.save()

    def complete_round(self, tasks):
        """Controller finished this round; no claim of physical verification."""
        for task in tasks:
            task['state'] = 'DELIVERED'
        self.save()
