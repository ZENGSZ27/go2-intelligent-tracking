import numpy as np
import pytest
from go2_perception.padded_redetection import padded_redetection


def test_secondary_detection_maps_back_to_current_image_without_creating_history():
    frame = np.zeros((100, 200, 3), dtype=np.uint8)
    primary = np.array([[50, 5, 90, 95, .18, 0]], dtype=np.float32)
    history = [(1, (50, 5, 90, 95), 0)]
    def infer(padded):
        assert padded.shape == (120, 240, 3)
        return np.array([[70, 15, 110, 105, .62, 0]], dtype=np.float32)
    output, used = padded_redetection(frame, primary, history, infer)
    assert used
    assert len(output) == 1
    assert np.allclose(output[0], [50, 5, 90, 95, .62, 0])


@pytest.mark.parametrize('history,score', [([], .1), ([(1,(50,5,90,95),0),(2,(50,5,90,95),0)], .1),
                                         ([(1,(50,5,90,95),0)], .8)])
def test_no_extra_inference_without_unique_history_or_with_reliable_primary(history, score):
    primary = np.array([[50,5,90,95,score,0]], dtype=np.float32)
    def forbidden(_):
        pytest.fail('unnecessary second inference')
    result, used = padded_redetection(np.zeros((100,200,3),np.uint8), primary, history, forbidden)
    assert not used
    assert result is primary


@pytest.mark.parametrize('secondary', [[], [[70,15,110,105,.2,0]], [[70,15,110,105,.9,1]],
    [[0,0,10,10,.9,0]], [[170,15,210,105,.9,0]], [[70,15,70,105,.9,0]],
    [[70,15,110,105,float('nan'),0]], [[70,15,110,105,.9,0],[71,15,111,105,.8,0]]])
def test_redetection_rejects_empty_weak_unrelated_invalid_or_ambiguous_boxes(secondary):
    primary = np.empty((0,6), dtype=np.float32)
    result, used = padded_redetection(np.zeros((100,200,3),np.uint8), primary,
        [(1,(50,5,90,95),0)], lambda _: np.array(secondary,dtype=np.float32).reshape(-1,6))
    assert not used
    assert len(result) == 0
