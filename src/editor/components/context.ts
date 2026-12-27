import { createContext, use } from 'react';
import type { Studio } from '../studio';

export const StudioContext = createContext<Studio | null>(null);

export function useStudio(): Studio {
  const studio = use(StudioContext);
  if (!studio) throw new Error('No studio');
  return studio;
}
