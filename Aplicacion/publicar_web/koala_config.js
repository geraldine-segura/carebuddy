const SUPABASE_URL = 'https://obsnuxybdglowwcjvlnd.supabase.co';
const SUPABASE_KEY = 'sb_publishable_sH27ODVKYEu4tpzAisUe7Q_K8m5bN97';
const sb = supabase.createClient(SUPABASE_URL, SUPABASE_KEY);
const TIEMPO_PARA_ALCANZAR_S = 8;
const TOLERANCIA_FIJA_S = 0.5;
const NOMBRE_EJ = {
  1: 'Apretar con la mano derecha',
  2: 'Apretar con la mano izquierda',
  3: 'Apretar con las dos manos',
  4: 'Inclinar a la mascota',
  5: 'Levantar y mover a la mascota',
  6: 'Abrazar e inclinar',
  7: 'Abrazar y llevar',
};
const UNIDAD_EJ = {
  1: 'N',
  2: 'N',
  3: 'N',
  4: '°',
  5: 'g',
  6: 'N',
  7: 'N'
};
const PLAN_EJEMPLO = [
  { tipo: 1, meta: 2.5, mantener_ms: 2000, tiempo_ms: 10000, repeticiones: 2 },
  { tipo: 2, meta: 2.5, mantener_ms: 2000, tiempo_ms: 10000, repeticiones: 2 },
  { tipo: 3, meta: 2.5, mantener_ms: 2000, tiempo_ms: 10000, repeticiones: 1 },
  { tipo: 4, meta: 8, mantener_ms: 1000, tiempo_ms: 10000, repeticiones: 1 },
  { tipo: 5, meta: 0.08, mantener_ms: 1500, tiempo_ms: 10000, repeticiones: 1 },
];
const hoyLocal = () => new Date().toLocaleDateString('en-CA');
