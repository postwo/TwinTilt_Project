import type { TrainAction, TrainState } from '../domain/train';
import { useActionApi } from './useActionApi';

export const useTraining = () => useActionApi<TrainState, TrainAction>('api/train', 3000);
