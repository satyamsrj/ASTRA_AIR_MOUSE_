/** @type {import('tailwindcss').Config} */
export default {
  content: ['./index.html', './src/**/*.{js,ts,jsx,tsx}'],
  theme: {
    extend: {
      colors: {
        // ── Crisp Daylight Studio Surfaces ──
        bg:        '#F4F6F8',
        surface:   '#FFFFFF',
        surface2:  '#F8FAFC',
        border:    '#E2E8F0',

        // ── Ink Typography ──
        text:      '#0F172A',
        muted:     '#64748B',
        disabled:  '#64748B',
        warn:      '#D97706',
        ok:        '#059669',
        critical:  '#DC2626',

        // ── Semantic Accents ──
        cyan:   '#0D9488',
        teal:   '#0D9488',
        amber:  '#D97706',
        green:  '#059669',
        red:    '#DC2626',
        orange: '#D97706',
      },
      fontFamily: {
        ui:   ['IBM Plex Sans', 'system-ui', 'sans-serif'],
        mono: ['JetBrains Mono', 'Fira Code', 'monospace'],
      },
      fontSize: {
        '2xs': ['0.625rem', { lineHeight: '0.875rem' }],
      },
      borderColor: {
        DEFAULT: '#E2E8F0',
      },
      keyframes: {
        pulse_slow: {
          '0%, 100%': { opacity: '1' },
          '50%':       { opacity: '0.4' },
        },
        scan: {
          '0%':   { transform: 'translateY(-100%)' },
          '100%': { transform: 'translateY(100%)' },
        },
        blink: {
          '0%, 100%': { opacity: '1' },
          '50%':       { opacity: '0' },
        },
      },
      animation: {
        pulse_slow: 'pulse_slow 2s ease-in-out infinite',
        scan:       'scan 3s linear infinite',
        blink:      'blink 1s step-end infinite',
      },
    },
  },
  plugins: [],
};
