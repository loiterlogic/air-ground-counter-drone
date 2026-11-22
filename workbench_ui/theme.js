'use strict';

const themePicker = document.getElementById('theme');
const themeStorageKey = 'agc-workbench-theme';
try {
  const saved = localStorage.getItem(themeStorageKey);
  if ([...themePicker.options].some(option => option.value === saved)) themePicker.value = saved;
} catch {
  // The theme can still be changed in the current page.
}
document.documentElement.dataset.theme = themePicker.value;
themePicker.addEventListener('change', () => {
  document.documentElement.dataset.theme = themePicker.value;
  try {
    localStorage.setItem(themeStorageKey, themePicker.value);
  } catch {
    // Browser storage can be unavailable.
  }
});
