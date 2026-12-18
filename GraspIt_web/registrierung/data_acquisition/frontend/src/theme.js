// Palette/typography adapted from absolute-orchestra's frontend-eiba-ts/src/theme.js
// so this standalone GUI is visually consistent with the platform it may join later.
import { createTheme, responsiveFontSizes } from '@mui/material/styles';

const theme = createTheme({
  palette: {
    mode: 'light',
    primary: { main: '#009374' },
    secondary: { main: '#F15A59' },
    background: { default: '#F8F9FA', paper: '#ffffff' },
    text: { primary: '#212529', secondary: '#6C757D' },
    divider: '#DEE2E6',
  },
  typography: {
    fontFamily: 'Inter, Arial, sans-serif',
    h4: { fontWeight: 700 },
    h6: { fontWeight: 600, fontSize: '1.05rem' },
    subtitle2: { fontWeight: 600, fontSize: '0.75rem', letterSpacing: 0.4, textTransform: 'uppercase' },
    body2: { fontSize: '0.875rem' },
    caption: { fontSize: '0.78rem' },
  },
  shape: { borderRadius: 12 },
  components: {
    MuiButton: {
      styleOverrides: {
        root: { textTransform: 'none', fontWeight: 600 },
      },
    },
    MuiCard: {
      styleOverrides: {
        root: { backgroundImage: 'none' },
      },
    },
    MuiTabs: {
      styleOverrides: {
        root: { minHeight: 44 },
      },
    },
    MuiTab: {
      styleOverrides: {
        root: { textTransform: 'none', fontWeight: 600, minHeight: 44 },
      },
    },
  },
});

export default responsiveFontSizes(theme);
