#pragma once
#include <SDL3/SDL.h>
void lab_connect(void);
void lab_xy(bool on);
bool lab_toggle(SDL_Window *scope);
void lab_close(void);
bool lab_event(const SDL_Event *event);
void lab_render(void);
bool lab_preview(const char *dir);
