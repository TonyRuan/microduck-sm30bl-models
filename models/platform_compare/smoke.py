"""Check that the standalone media, models, reference controllers and optional RL checkpoints agree."""
from bench import *
from summarize import report

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--policies',action='store_true')
    opt=p.parse_args()
    report()
    for k in ['biped','quad']:
        w=World(k)
        stored=json.loads((ROOT/'results'/k/'walk.json').read_text())
        trial,_=run(w,TESTS['walk'])
        show(k,'walk',trial)
        assert trial['pass_task'] and abs(stored['along_m']-trial['along_m'])<.02
        assert abs(trial['max_rms_Nm']-stored['max_rms_Nm'])<.02
        if opt.policies:
            from rl import evaluate
            from stable_baselines3 import PPO
            import torch
            torch.set_num_threads(1)
            for seed in [7,31,86]:
                path=ROOT/'runs'/k/f'ppo_{seed}.zip'
                model=PPO.load(path,device='cpu')
                r=evaluate(k,TESTS['walk'],model)
                archived=json.loads(path.with_suffix('.json').read_text())['episodes']['walk']
                print('PPO',k,seed,'seconds',r['seconds'],'within task',r['passed'],'matches archived result',r['passed']==archived['passed'])
    print('Paired replay and artifact checks completed.')
if __name__=='__main__':main()
