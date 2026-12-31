// Sends the form on submit.html by email through the FormSubmit service
// (formsubmit.co). If the service cannot be reached or refuses the message,
// a draft opens in the visitor's email program instead.
(function () {
  const $ = id => document.getElementById(id);
  const TO = ['awolek', 'charlotte.edu'].join('@');
  const say = text => { $('status').textContent = text; };

  // Prefill message box when arriving from a planner page's correction link.
  try {
    const page = new URLSearchParams(location.search).get('page');
    const notes = $('notes');
    if (page && page.length <= 2000 && notes && !notes.value.trim()) {
      notes.value = 'Page: ' + page + '\n\nCorrection or comment:\n';
      notes.setSelectionRange(notes.value.length, notes.value.length);
    }
  } catch (e) {}

  $('submit-form').addEventListener('submit', async e => {
    e.preventDefault();
    const message = $('notes').value.trim(), contact = $('contact').value.trim();
    if (!message) return;
    const subject = 'Dubins Paths Explorer: ' + message.split('\n')[0].slice(0, 80);
    const button = e.target.querySelector('button');
    button.disabled = true;
    say('Sending...');
    try {
      const r = await fetch('https://formsubmit.co/ajax/' + TO, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', Accept: 'application/json' },
        body: JSON.stringify({ _subject: subject, Message: message, 'Contact information': contact })
      });
      const data = await r.json();
      if (!r.ok || String(data.success) !== 'true') throw new Error(data.message);
      e.target.reset();
      say('Your message was sent.');
    } catch (err) {
      location.href = 'mailto:' + TO + '?subject=' + encodeURIComponent(subject) + '&body=' +
        encodeURIComponent(message + (contact ? '\n\nContact information: ' + contact : ''));
      say('The message could not be sent from this page. Your email program should now show a draft to send.');
    }
    button.disabled = false;
  });
})();
