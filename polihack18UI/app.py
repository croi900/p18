from flask import Flask, render_template, jsonify, request, redirect, url_for
from flask_sqlalchemy import SQLAlchemy
import os

app = Flask(__name__)

# Database Configuration
basedir = os.path.abspath(os.path.dirname(__file__))
app.config['SQLALCHEMY_DATABASE_URI'] = 'sqlite:///' + os.path.join(basedir, 'vending.db')
app.config['SQLALCHEMY_TRACK_MODIFICATIONS'] = False
MENU_SIGNAL_PATH = os.path.abspath(os.path.join(basedir, '..', 'menu_signal'))
DISPENSE_SIGNAL_PATH = os.path.abspath(os.path.join(basedir, '..', 'dispense_signal'))

db = SQLAlchemy(app)

# --- MODELS ---
class Restaurant(db.Model):
    id = db.Column(db.String(50), primary_key=True)
    name = db.Column(db.String(100), nullable=False)
    img = db.Column(db.String(100), nullable=False)
    items = db.relationship('MenuItem', backref='restaurant', lazy=True, cascade="all, delete-orphan")

class MenuItem(db.Model):
    id = db.Column(db.Integer, primary_key=True)
    restaurant_id = db.Column(db.String(50), db.ForeignKey('restaurant.id'), nullable=False)
    name = db.Column(db.String(100), nullable=False)
    emoji = db.Column(db.String(10), nullable=False)
    price = db.Column(db.String(20), nullable=False)

# --- SEED DATA ---
def seed_data():
    if Restaurant.query.first():
        return

    # Create Restaurants
    restaurants = [
        Restaurant(id="r1", name="Community Foods Bakery", img="burger.png"),
        Restaurant(id="r2", name="Da Pino", img="pasta.jpg"),
        Restaurant(id="r3", name="Pizzeria Rosa", img="pizza.png"),
        Restaurant(id="r4", name="La Miștic", img="taco.jpg"),
    ]
    db.session.add_all(restaurants)
    db.session.commit()

    # Create Menu Items
    menus = {
        "r1": [
            {"name": "Baiat Virgin #1", "emoji": "👦", "price": "100000 HUF"},
            {"name": "Baiat Virgin #2", "emoji": "👦", "price": "100001 HUF"},
            {"name": "Melc cu Nuca", "emoji": "🥐", "price": "5 RON"}
        ],
        "r2": [
            {"name": "California Roll", "emoji": "🍣", "price": "$8.50"},
            {"name": "Miso Soup", "emoji": "🥣", "price": "$3.50"},
            {"name": "Sashimi", "emoji": "🐟", "price": "$12.00"}
        ],
        "r3": [
            {"name": "Tacos", "emoji": "🌮", "price": "$3.00"},
            {"name": "Burrito", "emoji": "🌯", "price": "$7.50"},
            {"name": "Nachos", "emoji": "🧀", "price": "$6.00"}
        ],
        "r4": [
            {"name": "Pepperoni", "emoji": "🍕", "price": "$14.00"},
            {"name": "Cheese", "emoji": "🧀", "price": "$12.00"},
            {"name": "Breadsticks", "emoji": "🥖", "price": "$5.00"}
        ]
    }

    for r_id, items in menus.items():
        for item in items:
            db_item = MenuItem(restaurant_id=r_id, name=item['name'], emoji=item['emoji'], price=item['price'])
            db.session.add(db_item)
    
    db.session.commit()
    print("Database seeded!")

# --- ROUTES ---

@app.route('/')
def index():
    return render_template('landing.html')

@app.route('/order')
def order():
    restaurants = Restaurant.query.all()
    return render_template('index.html', restaurants=restaurants)

@app.route('/menu/<restaurant_id>')
def get_menu(restaurant_id):
    items = MenuItem.query.filter_by(restaurant_id=restaurant_id).all()
    # Serialize for JSON
    return jsonify([{
        'name': i.name,
        'emoji': i.emoji,
        'price': i.price or "N/A"
    } for i in items])

@app.route('/order_item', methods=['POST'])
def order_item():
    data = request.get_json(force=True, silent=True) or {}
    try:
        open(DISPENSE_SIGNAL_PATH, 'a').close()
        return jsonify({'ok': True})
    except OSError as e:
        return jsonify({'ok': False, 'error': str(e)}), 500

# --- ADMIN ROUTES ---

@app.route('/admin')
def admin_dashboard():
    restaurants = Restaurant.query.all()
    return render_template('admin/dashboard.html', restaurants=restaurants)

@app.route('/admin/restaurant/new', methods=['GET', 'POST'])
def admin_new_restaurant():
    if request.method == 'POST':
        r_id = request.form['id']
        name = request.form['name']
        img = request.form['img']
        
        if Restaurant.query.get(r_id):
            return "ID already exists", 400
            
        new_r = Restaurant(id=r_id, name=name, img=img)
        db.session.add(new_r)
        db.session.commit()
        return redirect(url_for('admin_dashboard'))
    return render_template('admin/restaurant_form.html')

@app.route('/admin/restaurant/delete/<id>')
def admin_delete_restaurant(id):
    r = Restaurant.query.get_or_404(id)
    db.session.delete(r)
    db.session.commit()
    return redirect(url_for('admin_dashboard'))

@app.route('/admin/menu/<restaurant_id>')
def admin_menu_list(restaurant_id):
    restaurant = Restaurant.query.get_or_404(restaurant_id)
    items = MenuItem.query.filter_by(restaurant_id=restaurant_id).all()
    return render_template('admin/menu_list.html', restaurant=restaurant, items=items)

@app.route('/admin/menu/<restaurant_id>/new', methods=['GET', 'POST'])
def admin_new_item(restaurant_id):
    if request.method == 'POST':
        name = request.form['name']
        emoji = request.form['emoji']
        price = request.form['price'] or "$0.00"
        
        new_item = MenuItem(restaurant_id=restaurant_id, name=name, emoji=emoji, price=price)
        db.session.add(new_item)
        db.session.commit()
        # Signal robot to start return leg when a menu item is added
        try:
            open(MENU_SIGNAL_PATH, 'a').close()
            print(f"[signal] menu item added, touched {MENU_SIGNAL_PATH}")
        except OSError as e:
            print(f"[signal] failed to touch menu signal file: {e}")
        return redirect(url_for('admin_menu_list', restaurant_id=restaurant_id))
    return render_template('admin/item_form.html', restaurant_id=restaurant_id)

@app.route('/admin/menu/delete/<int:item_id>')
def admin_delete_item(item_id):
    item = MenuItem.query.get_or_404(item_id)
    r_id = item.restaurant_id
    db.session.delete(item)
    db.session.commit()
    return redirect(url_for('admin_menu_list', restaurant_id=r_id))


if __name__ == '__main__':
    with app.app_context():
        db.create_all()
        seed_data()
    app.run(host='0.0.0.0', port=5000, debug=True)
