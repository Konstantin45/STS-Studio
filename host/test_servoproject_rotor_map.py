import math
import unittest
import numpy as np
from servoproject_rotor import fit
from servoproject_profile import _generated_table


class RotorMapTests(unittest.TestCase):
    @staticmethod
    def rows():
        rows=[]
        for turn in range(48):
            for phase in range(64):
                # Exactly33 negative residual bins, and different friction
                # residuals: swapping the named branches changes their meaning.
                cogging=-4.25 if phase<33 else 4.25*33/31
                friction=3.4+.7*math.cos(phase*2*math.pi/64)
                effort=cogging+(friction if turn%4<2 else -friction)
                rows.append([len(rows)*.01,0,effort,phase*32+(12 if turn%2 else 0)])
        return np.array(rows)

    @staticmethod
    def quartile(values,side):
        values=sorted(values);n=len(values)
        return values[n//8:n*3//8] if side=='lower' else values[-n*3//8:-n//8]

    def test_33_swapped_bins_use_saved_quantized_maps_at_held_phase(self):
        data=self.rows();model,proof=fit(data)
        trained=type(model)(data[proof['training_rows']],posRes=32)
        means={side:float(np.mean([v for values in trained.samplesList for v in self.quartile(values,side)]))
               for side in ('lower','upper')}
        swapped=sum(np.mean([v-means['lower'] for v in self.quartile(values,'lower')]+
                            [v-means['upper'] for v in self.quartile(values,'upper')])<0
                    for values in trained.samplesList)
        self.assertEqual(swapped,33)
        force=_generated_table(trained.cogging,512,True,'force')
        friction=_generated_table(trained.reducedFriction,512,True,'friction')
        self.assertEqual(len(force),512);self.assertEqual(len(friction),512)
        self.assertFalse(set(proof['training_rows'])&set(proof['held_out_rows']))
        for result in proof['branches']:
            side=result['branch'];sign=-1 if side=='lower' else 1
            errors=[];center_errors=[];float_errors=[]
            for phase in range(64):
                ids=[i for i in proof['held_out_rows'] if round(data[i,3]/32)%64==phase]
                ids=sorted(ids,key=lambda i:data[i,2]);n=len(ids)
                selected=ids[n//8:n*3//8] if side=='lower' else ids[-n*3//8:-n//8]
                for row in selected:
                    index=int(data[row,3])//4
                    prediction=force[index]+sign*friction[index]
                    errors.append((data[row,2]-prediction)**2)
                    center_errors.append((data[row,2]-force[phase*8]-sign*friction[phase*8])**2)
                    float_errors.append((data[row,2]-trained.cogging[index]-sign*trained.reducedFriction[index])**2)
            expected=math.sqrt(sum(errors)/len(errors))
            self.assertAlmostEqual(result['candidate_rms'],expected,places=12)
            self.assertNotAlmostEqual(expected,math.sqrt(sum(center_errors)/len(center_errors)),places=6)
            self.assertNotAlmostEqual(expected,math.sqrt(sum(float_errors)/len(float_errors)),places=6)

    def test_table_entry_matches_source_for_every_raw_motor_phase(self):
        for raw14 in range(16384):
            self.assertEqual((raw14//8)//4,((raw14//4)*512)//4096)


if __name__=='__main__':unittest.main()
