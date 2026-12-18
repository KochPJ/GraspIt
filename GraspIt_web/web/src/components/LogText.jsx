import React, { useLayoutEffect, useRef } from 'react';
import { Box } from '@mui/material';

// Console text that follows its end unless the user has scrolled up to read something.
export default function LogText({ text }) {
  const ref = useRef(null);
  const pinned = useRef(true);
  useLayoutEffect(() => {
    if (pinned.current && ref.current) ref.current.scrollTop = ref.current.scrollHeight;
  }, [text]);
  return (
    <Box
      ref={ref}
      component="pre"
      onScroll={(e) => {
        const el = e.currentTarget;
        pinned.current = el.scrollHeight - el.scrollTop - el.clientHeight < 24;
      }}
      sx={{
        m: 0, p: 1.5, flex: 1, minHeight: 0, overflow: 'auto', fontSize: 12, lineHeight: 1.45,
        fontFamily: 'ui-monospace, SFMono-Regular, Menlo, monospace', whiteSpace: 'pre-wrap', wordBreak: 'break-all',
        bgcolor: '#F8F9FA',
      }}
    >
      {text}
    </Box>
  );
}
