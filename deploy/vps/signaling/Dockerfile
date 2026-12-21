FROM python:3.12-slim

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONPATH=/app \
    SIGNALING_WEB_ROOT=/srv/web

WORKDIR /app

RUN useradd --create-home --uid 10001 app \
    && mkdir -p /var/lib/signaling \
    && chown -R app:app /var/lib/signaling \
    && chmod 700 /var/lib/signaling

COPY deploy/vps/signaling/requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt

COPY deploy/vps/signaling/signaling /app/signaling
COPY web /srv/web
RUN chown -R app:app /app /srv/web

USER app
EXPOSE 8000

CMD ["python", "-m", "signaling.app"]
