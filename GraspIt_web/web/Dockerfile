# The web service: the page (React + MUI + three.js), built here and served by nginx, which also
# forwards /api/sampler/* and /api/graspsim/* to the two services and the livestream player's requests
# to Isaac Sim (nginx/default.conf.template).

# ---- build: the page as static files ----------------------------------------------------------
FROM node:20-alpine AS build

WORKDIR /web
COPY package.json package-lock.json ./
RUN npm ci --no-audit --no-fund
COPY index.html vite.config.js ./
COPY public/ ./public/
COPY src/ ./src/
RUN npx vite build --outDir /dist --emptyOutDir

# ---- serve -------------------------------------------------------------------------------------
FROM nginx:1.27-alpine

COPY nginx/default.conf.template /etc/nginx/templates/default.conf.template
COPY --from=build /dist /usr/share/nginx/html
EXPOSE 80
