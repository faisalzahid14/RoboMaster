"""Compare the scalar update to the rounded numerical values on slide 14."""
from reduce import update
import math

def test_slide14():
    result = update(.500,.09,.2460,2.400,.0020**2)
    expected = dict(h=(.205395,1e-6), e=(.040605,1e-6), H=(.399334,1e-6),
                    S=(.014356,1e-6), K=(2.5035,1e-4), y=(.6017,5e-5),
                    P=(.000025,5e-7), after_residual=(.000373,1e-6))
    for field,(value,tolerance) in expected.items():
        assert abs(result[field]-value)<tolerance, (field,result[field])
    assert result['accepted'] and abs(math.sqrt(result['P'])*1000-5)<.02
    return result

if __name__ == '__main__':
    print(test_slide14())
